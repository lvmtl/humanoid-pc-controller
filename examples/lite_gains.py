"""Run the four Lite gain pairs under walk-v1 and the 50-step protocol."""

import argparse
import csv
import itertools
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from humanoid_pc import portable_walk as walk
from humanoid_pc import walk_suite as suite
from humanoid_pc.sweep import digest, environment, prepare
from humanoid_pc.topology import TopologyRobot
from humanoid_pc.walk_diagnostics import Diagnostics

GAINS = {"A": (8.0, 0.35), "B": (4.0, 0.35), "C": (8.0, 0.25), "D": (4.0, 0.25)}


def short_trial(source, profile, backend, name, folder, prefill, *, predictor=None):
    case = suite.CASES[name]
    rows = []
    folder.mkdir(parents=True, exist_ok=False)
    with TopologyRobot(source, backend=backend, feet=profile["feet"]) as robot:
        if predictor:
            walker = predictor(
                robot, profile["seed"], profile["kp"], profile["kd"], case.delay_ticks
            )
        else:
            walker = walk.Walker(robot, profile["seed"], profile["kp"], profile["kd"])
        with Diagnostics(walker, folder) as recorder:
            try:
                stop = suite.measure(
                    walker, case, rows, recorder=recorder, prefill=prefill
                )
            finally:
                with (folder / "trace.csv").open("x", newline="") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(suite.FIELDS)
                    writer.writerows(rows)
            result = suite.summarize(
                rows, walker.height, walker.weight, len(robot.names), case, stop
            )
            result.update(
                robot.metadata(),
                samples=len(rows),
                profile=profile,
                backend=backend,
                weight_n=walker.weight,
                height_m=walker.height,
                case=name,
                delay_fill="first_command" if prefill else "zero_torque",
                diagnostics=recorder.finish(result),
            )
    suite.write_json(folder / "summary.json", result)
    return result


def trial(task):
    root, group, backend, name, prefill = task
    source, profile = walk.load_profile("berkeley-lite")
    profile["kp"], profile["kd"] = GAINS[group]
    folder = root / group / backend / name
    if name == "endurance":
        result = walk.run_config(
            source, profile, backend, folder, steps=50, diagnostics=True
        )
    else:
        result = short_trial(source, profile, backend, name, folder, prefill)
    print(group, backend, name, result["status"], len(result["steps"]), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("protocol", choices=["short", "endurance", "prefill"])
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("expected at least one worker")
    root = prepare(args.out)
    prefill = args.protocol == "prefill"
    cases = {
        "short": suite.CASES,
        "endurance": ["endurance"],
        "prefill": ["delay-2ms", "delay-6ms"],
    }
    groups = ["A", "D"] if prefill else GAINS
    tasks = [
        (root, g, b, n, prefill)
        for g, b, n in itertools.product(groups, suite.BACKENDS, cases[args.protocol])
    ]
    manifest = {
        "environment": environment(),
        "controller_sha256": digest(walk),
        "fixture_sha256": digest(suite),
        "protocol": args.protocol,
        "gains": GAINS,
        "asset_sha256": suite.signature("berkeley-lite"),
        "trials": [],
    }
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        futures = [pool.submit(trial, task) for task in tasks]
        for task, future in zip(tasks, futures, strict=True):
            _, group, backend, name, _ = task
            try:
                row = future.result()
            except Exception as error:  # noqa: BLE001 - keep independent trials running
                row = {
                    "status": "ERROR",
                    "message": str(error),
                    "backend": backend,
                    "case": name,
                }
                print(group, backend, name, error, flush=True)
            manifest["trials"].append(dict(row, group=group))
            suite.write_json(root / "matrix.json", manifest)
    return int(any(row["status"] == "ERROR" for row in manifest["trials"]))


if __name__ == "__main__":
    raise SystemExit(main())
