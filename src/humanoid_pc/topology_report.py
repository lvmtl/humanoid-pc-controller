"""Portable joint tracking, Cartesian IK and unsupported-base balance trials."""

import csv
import json
import platform
import time
from pathlib import Path

import mujoco as mj
import numpy as np

from .topology import MODELS, TopologyRobot

FEET = {
    "op3": ("l_ank_roll_link", "r_ank_roll_link"),
    "berkeley-lite": ("left_foot", "right_foot"),
}


def run_trial(
    source, backend, task, out, feet=None, *, torque_limit=5.0, local_paths=True
):
    rows = []
    with TopologyRobot(
        source,
        backend=backend,
        feet=feet if task == "balance" else None,
        torque_limit=torque_limit,
    ) as robot:
        m, d = robot.model, robot.data
        weight = m.body_mass.sum() * 9.81
        duration = 6 if task == "balance" else 4
        samples = round(duration / m.opt.timestep)
        if task == "tracking":
            body = m.body(m.nbody - 1).name
            goal = d.body(body).xpos + robot.jacobian(body) @ np.full(
                len(robot.names), 0.01
            )
            _, ik_error = robot.solve_position(body, goal)
        else:
            ik_error = None
        for i in range(samples):
            t = i * m.opt.timestep
            ref = robot.home.copy()
            if task == "tracking":
                ref += 0.02 * (1 - np.cos(2 * np.pi * t / duration))
                ref = np.clip(ref, robot.bounds[:, 0], robot.bounds[:, 1])
            else:
                d.xfrc_applied[1, 1] = 0.025 * weight if 2 <= t < 2.1 else 0
            start = time.perf_counter_ns()
            q = robot.step(dict(zip(robot.names, ref, strict=True)))
            elapsed = (time.perf_counter_ns() - start) / 1000
            row = {
                "time_s": float(d.time),
                "rms_rad": float(np.sqrt(np.mean((q - ref) ** 2))),
                "peak_error_rad": float(np.max(abs(q - ref))),
                "peak_torque_Nm": float(max(abs(d.ctrl))),
                "step_us": elapsed,
            }
            if task == "balance":
                loads = np.zeros(2)
                other = 0
                for k, c in enumerate(d.contact):
                    if robot.floor not in c.geom:
                        continue
                    gid = c.geom[1] if c.geom[0] == robot.floor else c.geom[0]
                    body = m.geom_bodyid[gid]
                    if body not in robot.foot_ids:
                        other += 1
                    else:
                        wrench = np.zeros(6)
                        mj.mj_contactForce(m, d, k, wrench)
                        loads[robot.foot_ids.index(body)] += wrench[0]
                row.update(
                    tilt_deg=float(np.degrees(np.arccos(np.clip(d.xmat[1, 8], -1, 1)))),
                    base_speed=float(np.linalg.norm(d.qvel[:3])),
                    other_contact=other,
                    left_N=float(loads[0]),
                    right_N=float(loads[1]),
                    height_m=float(d.qpos[2]),
                )
            for j, name in enumerate(robot.names):
                row["target_" + name] = float(ref[j])
                row["position_" + name] = float(q[j])
            rows.append(row)
        last = rows[-500:]
        result = {
            **robot.metadata(),
            "model": str(source) if local_paths else Path(source).name,
            "backend": backend,
            "task": task,
            "duration_s": duration,
            "samples": len(rows),
            "max_joint_error_rad": max(r["peak_error_rad"] for r in rows),
            "joint_rms_rad": float(np.sqrt(np.mean([r["rms_rad"] ** 2 for r in rows]))),
            "step_p95_us": float(np.percentile([r["step_us"] for r in rows], 95)),
            "ik_error_m": ik_error,
        }
        if task == "tracking":
            checks = {
                "tracking": result["max_joint_error_rad"] < 0.06,
                "ik": ik_error < 0.002,
                "settled": max(r["rms_rad"] for r in last) < 0.03,
            }
        else:
            result["peak_tilt_deg"] = max(r["tilt_deg"] for r in rows)
            checks = {
                "upright": result["peak_tilt_deg"] < 5,
                "no_fall": min(r["height_m"] for r in rows)
                > 0.85 * rows[0]["height_m"],
                "sole_only": not any(r["other_contact"] for r in rows),
                "double_support": min(min(r["left_N"], r["right_N"]) for r in last)
                > 0.2 * weight,
                "settled": max(r["base_speed"] for r in last) < 0.02,
            }
        result["checks"] = {k: bool(v) for k, v in checks.items()}
        result["passed"] = all(result["checks"].values())
    if robot.manager:
        result["can"] = robot.manager.diagnostics()
    out.mkdir(parents=True, exist_ok=True)
    with (out / "trace.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    (out / "summary.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n"
    )
    return result


def run(sources, backends, out, feet=None):
    out = Path(out)
    trials = []
    for i, source in enumerate(sources):
        soles = feet or FEET.get(str(source))
        for backend in backends:
            tasks = ("tracking", "balance") if soles else ("tracking",)
            for task in tasks:
                trials.append(
                    run_trial(
                        source, backend, task, out / f"{i}-{backend}-{task}", soles
                    )
                )
    report = {
        "protocol": "topology-v1",
        "python": platform.python_version(),
        "mujoco": mj.__version__,
        "numpy": np.__version__,
        "platform": platform.platform(),
        "trials": trials,
        "passed": all(r["passed"] for r in trials),
    }
    (out / "benchmark.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n"
    )
    fields = [
        "model",
        "format",
        "joint_count",
        "backend",
        "task",
        "passed",
        "joint_rms_rad",
        "max_joint_error_rad",
        "peak_tilt_deg",
        "ik_error_m",
        "step_p95_us",
    ]
    with (out / "benchmark.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(trials)
    lines = [
        "# Topology benchmark results",
        "",
        "| Model | Backend | Task | Pass | Joint RMS (rad) | Tilt (deg) |",
        "| --- | --- | --- | --- | ---: | ---: |",
    ]
    for row in trials:
        tilt = f"{row['peak_tilt_deg']:.3f}" if "peak_tilt_deg" in row else "-"
        lines.append(
            f"| {row['model']} | {row['backend']} | {row['task']} | {row['passed']} | {row['joint_rms_rad']:.5f} | {tilt} |"
        )
    (out / "benchmark.md").write_text("\n".join(lines) + "\n")
    return report


def register(commands):
    p = commands.add_parser(
        "topology", help="Inspect arbitrary hinge-tree URDF or MJCF"
    )
    p.add_argument("model", help="op3, berkeley-lite, or path")
    p = commands.add_parser(
        "topology-benchmark", help="Compare topology-independent simulation trials"
    )
    p.add_argument("--model", action="append", help="Built-in ID or model path")
    p.add_argument(
        "--feet",
        nargs=2,
        metavar=("LEFT", "RIGHT"),
        help="Foot body names for one custom model",
    )
    p.add_argument(
        "--backend", choices=("mujoco", "virtual_can", "both"), default="both"
    )
    p.add_argument("--out", type=Path, default=Path("runs/topology"))


def execute(args):
    if args.cmd == "topology":
        with TopologyRobot(args.model) as robot:
            print(json.dumps(robot.metadata(), indent=2))
        return
    sources = args.model or list(MODELS)
    if args.feet and len(sources) != 1:
        raise ValueError("--feet requires exactly one model")
    backends = ("mujoco", "virtual_can") if args.backend == "both" else (args.backend,)
    report = run(sources, backends, args.out, args.feet)
    print(f"{len(report['trials'])} trials | {args.out}/benchmark.json")
    if not report["passed"]:
        raise RuntimeError("topology benchmark acceptance failed")
