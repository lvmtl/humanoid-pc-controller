import json
import sys
from contextlib import ExitStack
from dataclasses import asdict
from pathlib import Path

import yaml

from .bus import SocketCAN, VirtualBus, link_info
from .damiao import DEFAULT, Damiao, Profile
from .emulator import MotorEmulator
from .tools import Calibration, calibrate, sample


def register(commands):
    sub = commands.add_parser("can", help="single-axis CAN bench").add_subparsers(
        dest="action", required=True
    )
    for action in ("doctor", "calibrate", "demo"):
        p = sub.add_parser(action)
        p.add_argument("--config", type=Path, default=DEFAULT)
        if action == "demo":
            continue
        p.add_argument("--bus", choices=["virtual", "socketcan"], default="virtual")
        p.add_argument("--channel")
        p.add_argument("--samples", type=int, default=25)
        p.add_argument(
            "--timeout",
            type=float,
            default=2.0,
            help="total feedback deadline in seconds",
        )
        p.add_argument(
            "--inject", choices=["timeout", "overcurrent", "moving", "drift"]
        )
        if action == "calibrate":
            p.add_argument("--out", type=Path, required=True)
        else:
            p.add_argument("--calibration", type=Path)


def demo(profile):
    host, peer = VirtualBus.pair()
    motor = Damiao(host, profile)
    sim = MotorEmulator(peer, profile, 0.0)
    motor.enable()
    sim.process()
    if motor.read().status != 1:
        raise RuntimeError("virtual enable failed")
    goal = 0.25
    for _ in range(500):
        motor.command(goal, 0.0, 12.0, 1.5, 0.0)
        sim.process()
        f = motor.read()
        if f.status != 1:
            raise RuntimeError(f.label)
    motor.disable()
    sim.process()
    if motor.read().status != 0 or abs(f.position - goal) > 0.01:
        raise RuntimeError("virtual tracking failed")
    return {
        "source": "virtual",
        "steps": 500,
        "target_rad": goal,
        "final_rad": f.position,
        "disabled": True,
    }


def execute(a):
    p = Profile.load(a.config)
    if a.action == "demo":
        return demo(p)
    with ExitStack() as stack:
        emit = None
        if a.bus == "virtual":
            if a.channel is not None:
                raise ValueError("--channel requires --bus socketcan")
            bus, peer = VirtualBus.pair()
            sim = MotorEmulator(peer, p)
            source = "virtual"

            def emit(i):
                if a.inject == "timeout":
                    return
                if a.inject == "overcurrent":
                    sim.status = 10
                if a.inject == "moving":
                    sim.velocity = 0.3
                if a.inject == "drift":
                    sim.position += 0.004
                sim.publish()
        else:
            if not a.channel or a.inject:
                raise ValueError("SocketCAN needs --channel and forbids --inject")
            source = "socketcan/" + a.channel
            bus = stack.enter_context(SocketCAN(a.channel))
            link = link_info(a.channel)
        motor = Damiao(bus, p)
        report = {
            "source": source,
            "joint": p.joint,
            "motor_id": p.motor_id,
            "feedback_id": p.feedback_id,
            "samples": a.samples,
        }
        if a.bus == "socketcan":
            report["link"] = link
        if a.action == "calibrate":
            cal = calibrate(motor, source, a.samples, a.timeout, emit)
            cal.save(a.out)
            return dict(report, zero_rad=cal.zero_rad, file=str(a.out))
        cal = Calibration.load(a.calibration, p, source) if a.calibration else None
        frames = sample(motor, a.samples, a.timeout, emit)
        last = frames[-1]
        if cal:
            report["joint_rad"] = cal.position(last.position)
        return dict(
            report,
            last=asdict(last),
            state=last.label,
            peak_abs_rad_s=max(abs(f.velocity) for f in frames),
            peak_temp_c=max(max(f.mos_c, f.winding_c) for f in frames),
        )


def run(a):
    try:
        print(json.dumps(dict(ok=True, **execute(a)), indent=2, allow_nan=False))
    except (ValueError, RuntimeError, OSError, yaml.YAMLError, OverflowError) as e:
        print(json.dumps({"ok": False, "error": str(e)}), file=sys.stderr)
        raise SystemExit(1) from None
