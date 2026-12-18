import argparse
import csv
import time
from contextlib import nullcontext
from pathlib import Path

import numpy as np

from . import DEFAULT_CONFIG, Robot
from .bench import cli
from .demo import march


def plot(path, rows, names, backend):
    data = np.asarray(rows)
    end = data[-1, 0]
    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1020 {108 + 138 * ((len(names) + 1) // 2)}" font-family="monospace" fill="#162a41">',
        '<rect width="100%" height="100%" fill="#eef3f7"/>',
        f'<text x="22" y="34" font-size="21">Finch 12 / {backend} / {end:.3f} s</text>',
        '<text x="22" y="64" fill="#c34710">Target (rad)</text><text x="185" y="64" fill="#007575">Measured (rad)</text><text x="420" y="64">Time (s) →</text>',
    ]
    for i, name in enumerate(names):
        x, y = 20 + 500 * (i % 2), 84 + 138 * (i // 2)
        target, q = data[:, 1 + 4 * i : 3 + 4 * i].T
        peak = max(0.01, float(np.abs([target, q]).max()))
        error = np.sqrt(np.mean((target - q) ** 2))
        svg.append(
            f'<g transform="translate({x} {y})"><rect width="480" height="128" rx="7" fill="white"/><text x="12" y="21">{name}</text><text x="294" y="21" font-size="13">RMSE {error:.4f} rad</text><path d="M62 74H466" stroke="#cad5df"/><text x="9" y="42" font-size="11">+{peak:.2f}</text><text x="9" y="115" font-size="11">−{peak:.2f}</text>'
        )
        for values, color in [(target, "#e75b20"), (q, "#007575")]:
            points = " ".join(
                f"{62 + 404 * t / end:.2f},{74 - 39 * v / peak:.2f}"
                for t, v in zip(data[:, 0], values)
            )
            svg.append(
                f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="1.8"/>'
            )
        svg.append("</g>")
    path.write_text("".join(svg) + "</svg>", encoding="utf8")


def run(robot, steps, out, viewer=False):
    context = nullcontext()
    if viewer:
        import mujoco.viewer

        sim = robot.backend
        context = mujoco.viewer.launch_passive(sim.model, sim.data)
    rows = []
    with context as window:
        if window:
            window.cam.type = sim.mj.mjtCamera.mjCAMERA_FIXED
            window.cam.fixedcamid = 0
        start = time.monotonic()
        for i in range(1, steps + 1):
            if window and not window.is_running():
                break
            goals = march(i * robot.dt)
            state = robot.step(goals)
            rows.append(
                [state.time]
                + [
                    d[n]
                    for n in robot.names
                    for d in (goals, state.position, state.velocity, state.torque)
                ]
            )
            if window and i % max(1, robot.frequency // 60) == 0:
                window.sync()
                time.sleep(max(0, start + state.time - time.monotonic()))
    if not rows:
        return
    out.mkdir(parents=True, exist_ok=True)
    with (out / "trace.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            ["time_s"]
            + [
                f"{n}_{field}"
                for n in robot.names
                for field in ("target_rad", "q_rad", "dq_rad_s", "tau_cmd_Nm")
            ]
        )
        writer.writerows(rows)
    plot(out / "tracking.svg", rows, robot.names, type(robot.backend).__name__)
    print(
        f"OK | {len(rows)} steps | {rows[-1][0]:.3f} s | {out}/trace.csv | {out}/tracking.svg"
    )


def main():
    parser = argparse.ArgumentParser(prog="hpc")
    commands = parser.add_subparsers(dest="cmd", required=True)
    cli.register(commands)
    doctor = commands.add_parser(
        "doctor", help="validate config and simulate one neutral tick"
    )
    doctor.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    demo = commands.add_parser("demo", help="run Finch suspended march")
    demo.add_argument("--seconds", type=float, default=6)
    demo.add_argument("--viewer", action="store_true")
    demo.add_argument("--out", type=Path, default=Path("runs/finch"))
    for sub in [doctor, demo]:
        sub.add_argument("--backend", choices=["mock", "mujoco"], default="mujoco")
    args = parser.parse_args()
    if args.cmd == "can":
        return cli.run(args)
    try:
        if args.cmd == "doctor":
            robot = Robot(args.config, args.backend)
            robot.step(robot.get_state().position)
            print(
                f"OK | {args.backend} | {len(robot.names)} joints | {robot.frequency} Hz simulation | one step passed"
            )
        else:
            if args.viewer and args.backend != "mujoco":
                parser.error("viewer requires mujoco")
            if not 0.002 <= args.seconds <= 120:
                parser.error("seconds must be between 0.002 and 120")
            robot = Robot(backend=args.backend)
            run(robot, round(args.seconds * robot.frequency), args.out, args.viewer)
    except (RuntimeError, ValueError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
