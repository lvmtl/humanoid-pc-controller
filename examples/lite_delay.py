"""Evaluate a simulation-only predictor under the two walk-v1 torque delays."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path

from lite_gains import GAINS, short_trial

from humanoid_pc import portable_walk as walk
from humanoid_pc import walk_suite as suite
from humanoid_pc.prediction import PredictiveWalker
from humanoid_pc.sweep import environment, prepare


def trial(task):
    out, group, backend, case = task
    source, profile = walk.load_profile("berkeley-lite")
    profile["kp"], profile["kd"] = GAINS[group]
    folder = out / group / backend / case
    result = short_trial(
        source, profile, backend, case, folder, False, predictor=PredictiveWalker
    )
    print(group, backend, case, result["status"], result["duration_s"], flush=True)
    return dict(result, group=group)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=2)
    args = parser.parse_args()
    out = prepare(args.out)
    tasks = list(product([out], ["A", "D"], suite.BACKENDS, ["delay-2ms", "delay-6ms"]))
    data = {
        "environment": environment(),
        "protocol": "predictive-delay-v1",
        "asset_sha256": suite.signature("berkeley-lite"),
        "trials": [],
    }
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        for row in pool.map(trial, tasks):
            data["trials"].append(row)
            suite.write_json(out / "matrix.json", data)


if __name__ == "__main__":
    main()
