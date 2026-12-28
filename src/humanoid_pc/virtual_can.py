"""In-process multi-drop MIT networks driving a shared MuJoCo plant."""

import math
from dataclasses import replace
from pathlib import Path

import numpy as np
import yaml

from .bench.bus import VirtualBus
from .bench.damiao import DISABLE, ENABLE, Damiao, Profile, _decode, decode_feedback
from .bench.emulator import MotorEmulator
from .bench.tools import calibrate
from .robot import UniqueLoader

DEFAULT_MAP = Path(__file__).with_name("assets") / "finch_can.yaml"


class FeedbackRangeError(RuntimeError):
    """The plant advanced but the endpoint cannot encode the observed motion."""


class Drive(MotorEmulator):
    """A torque-mode endpoint. All rotors integrate together in MuJoCo."""

    def __init__(self, network, profile, bias):
        super().__init__(network.peer, profile, bias)
        self.network = network
        self.offset = bias
        self.driver = Damiao(network.host, profile)
        self.zero = calibrate(
            self.driver, "virtual_can/" + network.name, emit=lambda _: self.publish()
        )

    def accept(self, frame):
        if frame.data == DISABLE:
            self.status = 0
            self.torque = 0.0
        elif frame.data == ENABLE:
            self.status = 1
        else:
            if (
                self.status != 1
                or len(frame.data) != 8
                or frame.data[:7] == b"\xff" * 7
            ):
                raise RuntimeError("bad drive state or command")
            _, _, kp, kd, tau = _decode(self.profile.layout, frame.data)
            if kp or kd:
                raise RuntimeError("expected torque mode")
            self.torque = tau

    def measure(self, q, dq):
        self.position = self.offset + self.profile.direction * q
        self.velocity = self.profile.direction * dq


class Network:
    def __init__(self, name):
        self.name = name
        self.host, self.peer = VirtualBus.pair()
        self.commands = {}
        self.replies = {}
        self.tx = self.rx = 0

    def attach(self, profile, bias):
        ids = {profile.motor_id, profile.feedback_id}
        if ids.intersection(self.commands) or ids.intersection(self.replies):
            raise ValueError(f"duplicate CAN ID on {self.name}")
        drive = Drive(self, profile, bias)
        self.commands[profile.motor_id] = drive
        self.replies[profile.feedback_id] = drive
        return drive

    def dispatch(self):
        pending = self.commands.copy()
        while pending:
            frame = self.peer.recv(0.02)
            drive = pending.pop(frame.id, None)
            if drive is None:
                raise RuntimeError(f"{self.name}: unexpected command ID")
            drive.accept(frame)
            self.tx += 1

    def collect(self, inject):
        # Deliberately reverse delivery so clients cannot rely on send order.
        for drive in reversed(self.replies.values()):
            fault = inject.get(drive.profile.joint)
            if fault == "drop":
                continue
            if fault == "overcurrent":
                drive.status = 10
            p = drive.profile
            for value, bound, unit in (
                (drive.position, p.p_max, "rad"),
                (drive.velocity, p.v_max, "rad/s"),
            ):
                if math.isfinite(value) and abs(value) > bound:
                    raise FeedbackRangeError(
                        f"{p.joint}: motor feedback {value:.4f} {unit} exceeds ±{bound:g} {unit}"
                    )
            drive.publish()
            if fault == "duplicate":
                drive.publish()
        pending = self.replies.copy()
        result = {}
        while pending:
            try:
                frame = self.host.recv(0.02)
            except TimeoutError:
                missing = ", ".join(d.profile.joint for d in pending.values())
                raise RuntimeError(
                    f"{self.name}: feedback timeout: {missing}"
                ) from None
            d = pending.pop(frame.id, None)
            if d is None:
                raise RuntimeError(f"{self.name}: duplicate or unexpected feedback ID")
            f = decode_feedback(d.profile, frame)
            self.rx += 1
            if f.status != 1:
                raise RuntimeError(f"{d.profile.joint}: {f.label}")
            result[d.profile.joint] = (
                d.zero.position(f.position),
                f.velocity * d.profile.direction,
            )
        if not self.host.rx.empty():
            raise RuntimeError(f"{self.name}: duplicate feedback")
        return result


class MotorManager:
    """Synchronous batch controller. One complete feedback set per accepted tick."""

    def __init__(self, plant, joints, mapping=DEFAULT_MAP):
        self.plant = plant
        self.names = tuple(joints)
        self.networks = {}
        self.drives = {}
        self.pending = {}
        self.phase = "ready"
        self.ticks = 0
        routes = yaml.load(
            Path(mapping).read_text(encoding="utf8"), Loader=UniqueLoader
        )
        if not isinstance(routes, dict) or set(routes) != set(joints):
            raise ValueError("CAN mapping must cover every joint exactly once")
        base = Profile.load()
        if np.any(np.abs(plant.q) > 1e-9) or np.any(np.abs(plant.dq) > 1e-9):
            raise ValueError("virtual calibration requires stationary zero pose")
        for name, j in joints.items():
            r = routes[name]
            if not isinstance(r, dict) or set(r) != {
                "bus",
                "motor_id",
                "feedback_id",
                "direction",
                "encoder_bias",
            }:
                raise ValueError(f"invalid CAN route for {name}")
            bus = r["bus"]
            if not isinstance(bus, str) or not bus.isidentifier():
                raise ValueError("invalid bus name")
            p = replace(
                base,
                joint=name,
                motor_id=r["motor_id"],
                feedback_id=r["feedback_id"],
                direction=r["direction"],
            )
            bias = r["encoder_bias"]
            if (
                type(bias) not in (int, float)
                or not math.isfinite(bias)
                or any(abs(bias + p.direction * x) > p.p_max for x in [0, *j["range"]])
                or j["max_speed"] > p.v_max
            ):
                raise ValueError(f"invalid virtual encoder range for {name}")
            if bus not in self.networks:
                self.networks[bus] = Network(bus)
            self.drives[name] = self.networks[bus].attach(p, bias)
        self.limits = np.array(
            [min(j["max_torque"], base.t_max) for j in joints.values()]
        )
        self.q = np.zeros(len(joints))
        self.dq = np.zeros(len(joints))
        self.saturations = 0

    @property
    def bias(self):
        return self.plant.bias

    def inject(self, name, fault):
        if name not in self.drives or fault not in {"drop", "duplicate", "overcurrent"}:
            raise ValueError("expected known joint and drop, duplicate or overcurrent")
        self.pending[name] = fault

    def _dispatch(self):
        for net in self.networks.values():
            net.dispatch()

    def advance(self, tau):
        if self.phase not in {"ready", "running"}:
            raise RuntimeError("virtual group stopped")
        try:
            if self.phase == "ready":
                for d in self.drives.values():
                    d.driver.enable()
                self._dispatch()
                self.phase = "running"
            commands = np.clip(tau, -self.limits, self.limits)
            self.saturations += int(np.count_nonzero(commands != tau))
            for d, t in zip(self.drives.values(), commands, strict=True):
                d.driver.command(0.0, 0.0, 0.0, 0.0, float(t) * d.profile.direction)
            self._dispatch()
            applied = np.array(
                [d.torque * d.profile.direction for d in self.drives.values()]
            )
            self.plant.advance(applied)
            for d, q, dq in zip(
                self.drives.values(), self.plant.q, self.plant.dq, strict=True
            ):
                d.measure(float(q), float(dq))
            batch = {}
            for net in self.networks.values():
                batch.update(net.collect(self.pending))
            self.q, self.dq = np.array([batch[n] for n in self.names]).T
            self.ticks += 1
            return commands
        except FeedbackRangeError:
            self.stop(fault=True)
            raise
        except (ValueError, RuntimeError, OSError) as exc:
            self.stop(fault=True)
            raise RuntimeError(f"virtual CAN: {exc}") from exc

    def stop(self, fault=False):
        if self.phase in {"fault", "closed"}:
            return
        self.phase = "fault" if fault else "closed"
        self.plant.data.ctrl[:] = 0
        for d in self.drives.values():
            d.driver.disable()
        try:
            self._dispatch()
        finally:
            # A broken virtual bus must not leave any simulated endpoint enabled.
            for d in self.drives.values():
                d.status = 0
                d.torque = 0.0

    def diagnostics(self):
        return {
            "phase": self.phase,
            "ticks": self.ticks,
            "saturations": self.saturations,
            "buses": {
                b: {"tx": net.tx, "rx": net.rx} for b, net in self.networks.items()
            },
            "joints": {
                n: {
                    "bus": d.network.name,
                    "id": d.profile.motor_id,
                    "enabled": d.status == 1,
                    "zero_rad": d.zero.zero_rad,
                }
                for n, d in self.drives.items()
            },
        }
