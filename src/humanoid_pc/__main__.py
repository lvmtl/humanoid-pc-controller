import argparse
import csv
import json
import time
from contextlib import nullcontext
from pathlib import Path

import numpy as np
import yaml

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

        sim = robot.simulation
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
    from . import benchmark, inspect_cli, mission, sweep, topology_report

    cli.register(commands)
    mission.register(commands)
    benchmark.register(commands)
    topology_report.register(commands)
    inspect_cli.register(commands)
    sweep.register(commands)
    portable = commands.add_parser(
        "portable-walk", help="Run an alternating walking trial on a biped profile"
    )
    portable.add_argument(
        "profile",
        help="op3, berkeley-lite, berkeley-lite-endurance or a YAML profile path",
    )
    portable.add_argument(
        "--backend", choices=["mujoco", "virtual_can"], default="mujoco"
    )
    portable.add_argument(
        "--steps", type=int, default=4, help="Even step count from 2 to 100"
    )
    portable.add_argument(
        "--heading-gain", type=float, default=0.0, help="Bounded yaw correction, 0 to 1"
    )
    portable.add_argument(
        "--diagnostics",
        action="store_true",
        help="Record joint torques, support and failure timing",
    )
    portable.add_argument(
        "--fast",
        action="store_true",
        help="Use the optional native direct MuJoCo kernel",
    )
    portable.add_argument("--out", type=Path, default=Path("runs/portable-walk"))
    omni = commands.add_parser("omni", help="Finch 18 body-frame velocity sequence")
    omni.add_argument(
        "--cmd",
        dest="velocity",
        nargs=4,
        type=float,
        action="append",
        required=True,
        metavar=("VX", "VY", "WZ", "SECONDS"),
        help="forward, left (m/s), yaw (rad/s), even seconds; repeat for a route",
    )
    omni.add_argument("--backend", choices=["mujoco", "virtual_can"], default="mujoco")
    omni.add_argument("--viewer", action="store_true")
    omni.add_argument("--out", type=Path)
    walk = commands.add_parser(
        "walk", help="continuous Finch 18 walk with automatic stop"
    )
    walk.add_argument("--backend", choices=["mujoco", "virtual_can"], default="mujoco")
    walk.add_argument("--distance", type=float, default=1.0, help="meters, 0.3–2")
    walk.add_argument(
        "--length", type=float, default=0.10, help="nominal step length, 0.07–0.11 m"
    )
    walk.add_argument(
        "--cadence", type=float, default=24.0, help="18–30 steps per minute"
    )
    walk.add_argument(
        "--lift", type=float, default=0.045, help="swing height, 0.035–0.055 m"
    )
    walk.add_argument("--viewer", action="store_true")
    walk.add_argument("--out", type=Path)
    gait = commands.add_parser(
        "gait", help="Finch 18 single support, march or forward step"
    )
    gait.add_argument("--mode", choices=["step", "march", "hold"], default="step")
    gait.add_argument("--backend", choices=["mujoco", "virtual_can"], default="mujoco")
    gait.add_argument("--viewer", action="store_true")
    gait.add_argument("--out", type=Path)
    stand = commands.add_parser("stand", help="free-base squat-to-stand validation")
    stand.add_argument("--backend", choices=["mujoco", "virtual_can"], default="mujoco")
    stand.add_argument("--seconds", type=float, default=6.0)
    stand.add_argument(
        "--push", type=float, default=0.0, help="horizontal force (N), 3.2 to 3.3 s"
    )
    stand.add_argument("--viewer", action="store_true")
    stand.add_argument("--out", type=Path)
    report = commands.add_parser(
        "compare", help="compare Finch backends and export interactive replay"
    )
    report.add_argument("--seconds", type=float, default=6.0)
    report.add_argument("--out", type=Path, default=Path("runs/compare"))
    doctor = commands.add_parser(
        "doctor", help="validate config and simulate one neutral tick"
    )
    doctor.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    demo = commands.add_parser("demo", help="run Finch suspended march")
    demo.add_argument("--seconds", type=float, default=6)
    demo.add_argument("--viewer", action="store_true")
    demo.add_argument("--out", type=Path, default=None)
    for sub in [doctor, demo]:
        sub.add_argument("--can-map", type=Path)
        sub.add_argument(
            "--backend", choices=["mock", "mujoco", "virtual_can"], default="mujoco"
        )
    from .studio import cli as studio

    studio.register(commands)
    from . import experiments

    experiments.register(commands)
    args = parser.parse_args()
    if args.cmd == "can":
        return cli.run(args)
    try:
        if args.cmd in ("import", "optimize", "validate"):
            return experiments.execute(args)
        if args.cmd in ("studio", "visualize"):
            return studio.execute(args)
        if args.cmd in ("sweep", "compare-runs"):
            return sweep.execute(args)
        if args.cmd == "inspect":
            return inspect_cli.execute(args)
        if args.cmd == "portable-walk":
            from .portable_walk import run as run_walk_trial

            report = run_walk_trial(
                args.profile,
                args.backend,
                args.out,
                steps=args.steps,
                heading_gain=args.heading_gain,
                fast=args.fast,
                diagnostics=args.diagnostics,
            )
            print(
                f"{len(report['steps'])} measured steps | {report['distance_m']:.4f} m | {args.out}/summary.json"
            )
            if not report["passed"]:
                raise RuntimeError("walking acceptance failed")
            return
        if args.cmd in ("topology", "topology-benchmark"):
            return topology_report.execute(args)
        if args.cmd in ("models", "benchmark"):
            return benchmark.execute(args)
        if args.cmd in ("teleop", "navigate"):
            return mission.execute(args)
        if args.cmd == "omni":
            from .omni_report import run_omni

            out = args.out or Path("runs") / ("omni_" + args.backend)
            result = run_omni(out, args.velocity, args.backend, args.viewer)
            x, y, yaw = result["measured_xyyaw"]
            print(
                f"{args.backend} | {result['measured_steps']} steps | x={x:.4f} m y={y:.4f} m yaw={yaw:.4f} rad | {out}/summary.json"
            )
            if not result["passed"]:
                raise RuntimeError(
                    "failed: "
                    + ", ".join(k for k, v in result["checks"].items() if not v)
                )
            return
        if args.cmd == "walk":
            from .walk_report import run_walk

            out = args.out or Path("runs") / ("walk_" + args.backend)
            result = run_walk(
                out,
                args.backend,
                args.viewer,
                distance=args.distance,
                length=args.length,
                cadence=args.cadence,
                lift=args.lift,
            )
            print(
                f"{args.backend} | {result['measured_steps']} steps | {result['distance_m']:.5f} m | {out}/summary.json"
            )
            if not result["passed"]:
                raise RuntimeError(
                    "failed: "
                    + ", ".join(k for k, v in result["checks"].items() if not v)
                )
            return
        if args.cmd == "gait":
            from .gait_report import run_gait

            out = args.out or Path("runs") / ("gait_" + args.mode + "_" + args.backend)
            result = run_gait(args.mode, args.backend, out, args.viewer)
            print(
                f"{args.mode} | {args.backend} | {result['steps']} steps | {out}/summary.json"
            )
            if not result["passed"]:
                raise RuntimeError(
                    "failed: "
                    + ", ".join(k for k, v in result["checks"].items() if not v)
                )
            return
        if args.cmd == "stand":
            from .stand_report import trial

            out = args.out or Path("runs") / ("stand_" + args.backend)
            result = trial(args.backend, out, args.seconds, args.push, args.viewer)
            print(
                f"{args.backend} | rise {result['rise_m']:.3f} m | minimum support margin {result['min_margin_m']:.3f} m | {out}/summary.json"
            )
            if not result["passed"]:
                raise RuntimeError("standing criteria failed")
            return
        if args.cmd == "compare":
            from .compare import compare

            stats = compare(args.seconds, args.out)
            print(
                f"{stats['steps']} steps | max difference {stats['max_abs_delta_rad']:.7f} rad | {args.out}/index.html"
            )
            return
        if args.cmd == "doctor":
            with Robot(args.config, args.backend, can_map=args.can_map) as robot:
                robot.step(robot.get_state().position)
                print(
                    f"OK | {args.backend} | {len(robot.names)} joints | {robot.frequency} Hz simulation | one step passed"
                )
                if robot.manager:
                    print(json.dumps(robot.manager.diagnostics(), indent=2))
        else:
            if args.viewer and args.backend == "mock":
                parser.error("viewer requires mujoco or virtual_can")
            if not 0.002 <= args.seconds <= 120:
                parser.error("seconds must be between 0.002 and 120")
            out = args.out or Path(
                "runs/virtual_can" if args.backend == "virtual_can" else "runs/finch"
            )
            with Robot(backend=args.backend, can_map=args.can_map) as robot:
                run(robot, round(args.seconds * robot.frequency), out, args.viewer)
            if robot.manager and out.is_dir():
                (out / "can.json").write_text(
                    json.dumps(robot.manager.diagnostics(), indent=2), encoding="utf8"
                )
    except (RuntimeError, ValueError, OSError, yaml.YAMLError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
