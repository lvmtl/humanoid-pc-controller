"""Shared simulation loop for desktop operation and headless acceptance."""

import csv
import json
import time
from contextlib import nullcontext
from pathlib import Path

import numpy as np

from .live import ZERO, Live
from .navigation import Obstacle, navigate, scene
from .standing import DT
from .teleop import demo, desktop


def run(
    out,
    backend="mujoco",
    device="demo",
    goal=None,
    obstacles=(),
    viewer=False,
    timeout=60.0,
):
    if not 0.02 <= timeout <= 600:
        raise ValueError("timeout must be in [0.02,600] seconds")
    if goal is not None:
        goal = np.asarray(goal, dtype=float)
        if goal.shape != (2,) or not np.isfinite(goal).all():
            raise ValueError("expected finite XY goal")
        device = "navigation"
    elif device not in ("demo", "keyboard", "xbox"):
        raise ValueError("unknown input")
    elif device != "demo":
        viewer = True
    rows = []
    xy = np.zeros(2)
    mode = device
    peak = 0.0
    gap = np.inf
    settled = 0
    end = "timeout"
    with (
        Live(backend, xml=scene(goal, obstacles)) as s,
        desktop(s, device) if viewer else nullcontext() as poll,
    ):
        manual_lock = s.latched
        next_frame = time.monotonic()
        for k in range(round(timeout / DT)):
            t = k * DT
            for i, o in enumerate(obstacles):
                s.d.mocap_pos[i, :2] = o.center(t)
            if k % 10 == 0:
                v, stop, reset = ZERO, False, False
                if poll:
                    frame = poll(mode)
                    if frame is None:
                        end = "closed"
                        break
                    v, stop, reset = frame
                    if stop:
                        manual_lock = True
                    elif reset and s.phase == "stand" and not np.any(v):
                        manual_lock = False
                if goal is not None:
                    v, mode = navigate(s.anchor, goal, obstacles, t)
                    if reset:
                        v = ZERO
                elif device == "demo":
                    v, brake, resume = demo(t)
                    stop = stop or brake
                    reset = reset or (resume and not manual_lock)
                s.send(v, stop=stop, reset=reset)
                if poll:
                    next_frame += 0.02
                    time.sleep(max(0.0, next_frame - time.monotonic()))
                    next_frame = max(next_frame, time.monotonic() - 0.02)
            s.step()
            forces, _, other = s.contacts()
            if other or forces.sum() < 1:
                raise RuntimeError("collision or loss of support")
            peak = max(
                peak, float(np.degrees(np.arccos(np.clip(s.d.xmat[s.body, 8], -1, 1))))
            )
            for o in obstacles:
                gap = min(gap, float(o.gap(s.d.qpos[:2], np.zeros(2), t, 0)))
            if (
                s.phase == "stand"
                and min(forces) > 0.25 * s.weight
                and np.linalg.norm(s.d.qvel[:3]) < 0.02
            ):
                settled += 1
            else:
                settled = 0
            if k % 10 == 0:
                xy = (s.measured(0)[:2] + s.measured(1)[:2]) / 2
                rows.append(
                    {
                        "time_s": t,
                        "base_x": s.d.qpos[0],
                        "base_y": s.d.qpos[1],
                        "x_m": xy[0],
                        "y_m": xy[1],
                        "yaw_rad": s.imu.yaw,
                        "mode": mode,
                        "phase": s.phase,
                        "locked": int(s.latched),
                        "vx": s.twist[0],
                        "vy": s.twist[1],
                        "wz": s.twist[2],
                        "steps": s.steps,
                    }
                )
                if settled >= 500 and not s.latched:
                    if (
                        goal is not None
                        and mode == "arrived"
                        and np.linalg.norm(goal - xy) < 0.02
                    ):
                        end = "arrived"
                        break
                    if device == "demo" and t > 12:
                        end = "complete"
                        break
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    with (out / "trace.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0] if rows else ["time_s"])
        writer.writeheader()
        writer.writerows(rows)
    passed = (
        peak < 5
        and gap > 0
        and (end in ("complete", "arrived") or device in ("keyboard", "xbox"))
    )
    result = {
        "obstacles": [vars(o) for o in obstacles],
        "passed": bool(passed),
        "backend": backend,
        "device": device,
        "end": end,
        "steps": s.steps,
        "xy_m": xy.tolist(),
        "peak_tilt_deg": peak,
        "elapsed_s": float(s.d.time),
        "settled": settled >= 500,
        "locked": s.latched,
        "goal_m": None if goal is None else goal.tolist(),
        "error_m": None if goal is None else float(np.linalg.norm(goal - xy)),
        "min_base_margin_m": float(gap) if obstacles else None,
        "yield_s": 0.02 * sum(r["mode"] == "yield" for r in rows),
    }
    if s.manager:
        result["can"] = s.manager.diagnostics()
    (out / "summary.json").write_text(json.dumps(result, indent=2, allow_nan=False))
    if rows:
        template = Path(__file__).with_name("assets") / "mission.html"
        payload = json.dumps(
            [result, rows], allow_nan=False, separators=(",", ":")
        ).replace("<", "\\u003c")
        (out / "index.html").write_text(
            template.read_text(encoding="utf8").replace("__DATA__", payload),
            encoding="utf8",
        )
    return result


def register(commands):
    for name in ("teleop", "navigate"):
        p = commands.add_parser(
            name,
            help="Finch 18 live inputs" if name == "teleop" else "world XY navigation",
        )
        if name == "teleop":
            p.add_argument(
                "--input", choices=("keyboard", "xbox", "demo"), default="keyboard"
            )
        else:
            p.add_argument(
                "--goal", nargs=2, type=float, required=True, metavar=("X", "Y")
            )
            p.add_argument(
                "--obstacle",
                nargs=5,
                type=float,
                action="append",
                default=[],
                metavar=("X", "Y", "VX", "VY", "R"),
            )
        p.add_argument("--backend", choices=("mujoco", "virtual_can"), default="mujoco")
        p.add_argument("--viewer", action="store_true")
        p.add_argument("--timeout", type=float, default=60.0)
        p.add_argument("--out", type=Path)


def execute(args):
    out = args.out or Path("runs") / (args.cmd + "_" + args.backend)
    result = run(
        out,
        args.backend,
        getattr(args, "input", "demo"),
        getattr(args, "goal", None),
        [Obstacle(*o) for o in getattr(args, "obstacle", [])],
        args.viewer,
        args.timeout,
    )
    print(f"{result['end']} | {result['steps']} steps | {out}/summary.json")
    if not result["passed"]:
        raise RuntimeError("mission incomplete or acceptance checks failed")
