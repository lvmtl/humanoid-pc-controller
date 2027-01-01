"""Recheck the frozen Lite scenarios with online latency tracking."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path

from adaptive_pairs import held_out
from audit_recovery import audit_trial, read
from recovery_pairs import LITE, recovery

from humanoid_pc.sweep import environment, prepare
from humanoid_pc.walk_suite import write_json


def trial(task):
    root, (name, backend), index, scenario = task
    path = root / backend / str(index)
    result = recovery.trial(name, backend, scenario, False, path, dynamic=True)
    audit_trial(
        path,
        read(path / "summary.json"),
        scenario,
        {
            "deadline_ticks": recovery.DEADLINE,
            "budget_ticks": recovery.BUDGET,
            "pulse_ticks": recovery.PULSE,
        },
    )
    print(
        backend,
        index,
        result["recovered"],
        result["peak_tilt_deg"],
        result["estimated_delay"],
        flush=True,
    )
    return {
        "backend": backend,
        "index": index,
        **{
            k: result[k]
            for k in (
                "recovered",
                "peak_tilt_deg",
                "estimated_delay",
                "stop_reason",
                "first_failure_s",
                "trace_sha256",
                "recovery_s",
            )
        },
    }


def nominal(task):
    root, (name, backend) = task
    result = recovery.trial(
        name, backend, None, False, root / backend, steps=50, dynamic=True
    )
    print(backend, result["passed"], result["peak_tilt_deg"], flush=True)
    return {
        key: result[key]
        for key in (
            "backend",
            "passed",
            "samples",
            "checks",
            "peak_tilt_deg",
            "distance_m",
            "trace_sha256",
        )
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=2)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--regression", action="store_true")
    mode.add_argument("--nominal", action="store_true")
    args = parser.parse_args()
    if not 1 <= args.jobs <= 16:
        parser.error("Use 1 to 16 workers")
    root = prepare(args.out)
    if args.nominal:
        with ProcessPoolExecutor(min(args.jobs, 2)) as pool:
            rows = list(pool.map(nominal, product([root], LITE)))
        write_json(
            root / "results.json", {"environment": environment(), "trials": rows}
        )
        if not all(r["passed"] for r in rows):
            raise SystemExit(1)
        return
    cases = list(held_out())
    indices = [0, 2, 3, 20, 28] if args.regression else range(len(cases))
    tasks = [(root, model, i, cases[i]) for i, model in product(indices, LITE)]
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(trial, tasks))
    write_json(root / "results.json", {"environment": environment(), "trials": rows})
    if not all(r["recovered"] for r in rows):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
