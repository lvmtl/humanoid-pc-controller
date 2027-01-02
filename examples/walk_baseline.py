"""Measure repeated OP3 walks and check trace and torque reproducibility."""

import argparse
import hashlib
import json
import math
import re
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from statistics import median
from time import perf_counter
from unittest.mock import patch

import numpy as np

from humanoid_pc import portable_walk as walk
from humanoid_pc.sweep import prepare

SUMMARY_FIELDS = (
    "passed",
    "checks",
    "samples",
    "peak_tilt_deg",
    "final_speed_m_s",
    "distance_m",
    "timestep_s",
    "python",
    "numpy",
    "mujoco",
    "platform",
)


def trial(task):
    root, steps, index, fast = task
    folder = root / f"{steps}-{index}"
    torque = hashlib.sha256()
    apply = walk.Walker.apply

    def measured(self, command):
        torque.update(np.asarray(command, dtype="<f8").tobytes())
        return apply(self, command)

    start = perf_counter()
    if fast:
        result = walk.run("op3", "mujoco", folder, steps=steps, fast=True)
        digest = result["torque_sha256"]
    else:
        with patch.object(walk.Walker, "apply", measured):
            result = walk.run("op3", "mujoco", folder, steps=steps)
        digest = torque.hexdigest()
    elapsed = perf_counter() - start
    with (folder / "trace.csv").open("rb") as stream:
        trace = hashlib.file_digest(stream, "sha256").hexdigest()
    print(steps, index, elapsed, result["passed"], flush=True)
    return dict(
        steps=steps,
        repeat=index,
        elapsed_s=elapsed,
        trace=trace,
        torque=digest,
        events=len(result["steps"]),
        **{k: result[k] for k in SUMMARY_FIELDS},
    )


def summarize(rows, horizons, repeat):
    if repeat < 1 or not horizons or len(rows) != repeat * len(horizons):
        raise ValueError("Unexpected trial count")
    medians = {}
    for n in horizons:
        group = [r for r in rows if r["steps"] == n]
        if (
            sorted(r["repeat"] for r in group) != list(range(repeat))
            or len({(r["trace"], r["torque"]) for r in group}) != 1
            or not all(
                r["passed"] is True
                and all(
                    r["checks"].get(k) is True
                    for k in (
                        "complete",
                        "alternating_steps",
                        "upright",
                        "stopped",
                        "forward",
                    )
                )
                and all(re.fullmatch("[a-f0-9]{64}", r[k]) for k in ("trace", "torque"))
                and 0 < r["elapsed_s"] < math.inf
                and r["events"] == n
                and r["timestep_s"] == 0.002
                and r["samples"] == 3500 + 2250 * n
                for r in group
            )
        ):
            raise ValueError(f"Failed or inconsistent {n}-step trials")
        medians[n] = median(r["elapsed_s"] for r in group)
    return medians


def verify(root, horizons, repeat):
    from audit_endurance import audit

    report = json.loads((root / "baseline.json").read_text())
    rows = report["trials"]
    if (
        report["repeat"] != repeat
        or not 1 <= report["jobs"] <= 16
        or not 0 < report["wall_s"] < math.inf
        or not math.isclose(
            report["runs_per_hour"], len(rows) * 3600 / report["wall_s"]
        )
    ):
        raise ValueError("Invalid timing metadata")
    medians = summarize(rows, horizons, repeat)
    inputs = None
    for row in rows:
        folder = root / f"{row['steps']}-{row['repeat']}"
        saved = json.loads((folder / "summary.json").read_text())
        identity = [
            saved[k]
            for k in (
                "source_sha256",
                "mesh_sha256",
                "profile",
                "contact",
                "python",
                "numpy",
                "mujoco",
                "platform",
            )
        ]
        if inputs is None:
            inputs = identity
        if (
            (
                report.get("kernel") == "cpp"
                and (
                    saved.get("kernel") != "cpp"
                    or saved.get("torque_sha256") != row["torque"]
                )
            )
            or inputs != identity
            or saved["backend"] != "mujoco"
            or saved["profile"]["model"] != "op3"
            or audit(folder / "trace.csv", saved) != row["trace"]
            or saved["requested_steps"] != row["steps"]
            or any(saved[k] != row[k] for k in SUMMARY_FIELDS)
        ):
            raise ValueError(f"Benchmark mismatch in {folder}")
    return medians


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument(
        "--fast", action="store_true", help="Benchmark the native kernel"
    )
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--repeat", type=int, default=10)
    parser.add_argument("--steps", nargs="+", type=int, default=[4, 50, 100])
    parser.add_argument(
        "--check",
        action="store_true",
        help="Reconstruct events from retained CSV files instead of simulating",
    )
    args = parser.parse_args()
    if (
        not 1 <= args.jobs <= 16
        or args.repeat < 1
        or len(set(args.steps)) != len(args.steps)
    ):
        parser.error("Use 1 to 16 jobs, positive repetitions and unique step counts")
    for n in args.steps:
        walk.validate_steps(n)
    if args.check:
        print(verify(args.out, args.steps, args.repeat))
        return
    root = prepare(args.out)
    tasks = [
        (root, n, i, args.fast)
        for n in sorted(args.steps, reverse=True)
        for i in range(args.repeat)
    ]
    start = perf_counter()
    with ProcessPoolExecutor(min(args.jobs, len(tasks))) as pool:
        rows = list(pool.map(trial, tasks))
    elapsed = perf_counter() - start
    report = {
        "kernel": "cpp" if args.fast else "reference",
        "jobs": args.jobs,
        "repeat": args.repeat,
        "wall_s": elapsed,
        "runs_per_hour": len(rows) * 3600 / elapsed,
        "trials": rows,
    }
    (root / "baseline.json").write_text(json.dumps(report, indent=2) + "\n")
    print(verify(root, args.steps, args.repeat))


if __name__ == "__main__":
    main()
