"""Pair fixed and sliding estimators on deterministic Lite disturbances."""

import argparse
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path

import numpy as np
from audit_recovery import audit_trial, read
from recovery_pairs import LITE, recorded_scenarios, recovery

from humanoid_pc.sweep import environment, prepare
from humanoid_pc.walk_suite import write_json

MODES = ("step", "periodic", "jitter", "random")


def schedule(mode, seed=170091):
    ticks = np.arange(recovery.DEADLINE)
    if mode == "step":
        return np.select(
            [ticks < 1500, ticks < 3500, ticks < 4800, ticks < 7000], [0, 6, 15, 4], 0
        )
    if mode == "periodic":
        return np.rint(7.5 * (1 - np.cos(2 * np.pi * ticks / 1500))).astype(int)
    rng = np.random.default_rng(seed)
    if mode == "jitter":
        return np.clip(schedule("periodic") + rng.integers(-1, 2, len(ticks)), 0, 15)
    if mode == "random":
        return rng.integers(0, 16, len(ticks))
    raise ValueError("Unknown delay mode")


def validation():
    path = (
        Path(__file__).resolve().parents[1] / "docs/benchmarks/dynamic-validation.json"
    )
    content = path.read_bytes()
    if (
        hashlib.sha256(content).hexdigest()
        != "875247857481907cc0b3f5b5e8925962a506213e8a071f403e79cdf2cb7dfb8f"
    ):
        raise ValueError("Changed validation scenarios")
    rows = json.loads(content)
    cases = recorded_scenarios(row["scenario"] for row in rows)
    return [(row["mode"], case) for row, case in zip(rows, cases, strict=True)]


def run(task):
    root, (name, backend), (mode, scenario), arm = task
    path = root / backend / mode / str(scenario.seed) / arm
    latency = schedule(mode, scenario.seed)
    result = recovery.trial(
        name,
        backend,
        scenario,
        False,
        path,
        adaptive=arm == "adaptive",
        dynamic=arm == "dynamic",
        latency_ms=latency,
    )
    audit_trial(
        path,
        read(path / "summary.json"),
        scenario,
        {
            "deadline_ticks": recovery.DEADLINE,
            "budget_ticks": recovery.BUDGET,
            "pulse_ticks": recovery.PULSE,
        },
        latency_ms=latency,
    )
    with np.load(path / "latency.npz") as data:
        estimate = data["estimates"][1:, 0]
        mae = float(np.abs(estimate - latency[: len(estimate)]).mean())
    print(
        backend,
        mode,
        arm,
        result["recovered"],
        round(mae, 3),
        result["first_failure_s"],
        flush=True,
    )
    return {
        "mode": mode,
        "mae_ms": mae,
        **{
            k: result[k]
            for k in (
                "backend",
                "controller",
                "scenario",
                "samples",
                "peak_tilt_deg",
                "recovered",
                "first_failure_s",
                "stop_reason",
                "trace_sha256",
                "latency_sha256",
            )
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument(
        "--validation",
        action="store_true",
        help="Run the frozen 30-case validation set with the dynamic controller",
    )
    args = parser.parse_args()
    if not 1 <= args.jobs <= 16:
        parser.error("Use 1 to 16 workers")
    root = prepare(args.out)
    if args.validation:
        cases = validation()
        arms = ("dynamic",)
    else:
        cases = [
            (mode, recovery.Scenario(170091, 4215, 0.055, 0.9, 0)) for mode in MODES
        ]
        arms = ("dynamic", "adaptive")
    tasks = product([root], LITE, cases, arms)
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(run, tasks))
    write_json(root / "results.json", {"environment": environment(), "trials": rows})
    for _, backend in LITE:
        outcomes = [
            r["recovered"]
            for r in rows
            if r["backend"] == backend and r["controller"] == "dynamic"
        ]
        if sum(outcomes) / len(outcomes) < (0.90 if args.validation else 1):
            raise SystemExit(1)


if __name__ == "__main__":
    main()
