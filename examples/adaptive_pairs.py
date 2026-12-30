"""Check latency estimation and balance using frozen, paired Lite disturbances."""

import argparse
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path

from audit_recovery import audit_trial, read
from predictive_pairs import confirmation_scenarios
from recovery_pairs import LITE, recorded_scenarios, recovery

from humanoid_pc.sweep import environment, prepare


def held_out():
    path = (
        Path(__file__).resolve().parents[1] / "docs/benchmarks/adaptive-scenarios.json"
    )
    content = path.read_bytes()
    if (
        hashlib.sha256(content).hexdigest()
        != "29444e4afc7ae24636c1ffb757a4e46a9c1aa2613c416243953e3c44d8ac77c7"
    ):
        raise ValueError("Changed adaptive evaluation scenarios")
    return recorded_scenarios(json.loads(content))


def audit(folder, scenario):
    result = read(folder / "summary.json")
    audit_trial(
        folder,
        result,
        scenario,
        {
            "deadline_ticks": recovery.DEADLINE,
            "budget_ticks": recovery.BUDGET,
            "pulse_ticks": recovery.PULSE,
        },
    )
    if (
        result["controller"] == "adaptive"
        and result["estimated_delay"] != scenario.delay_ticks
    ):
        raise ValueError(f"Incorrect estimated delay in {folder}")
    return {
        key: result[key]
        for key in (
            "recovered",
            "peak_tilt_deg",
            "trace_sha256",
            "first_failure_s",
            "stop_reason",
            "estimated_delay",
            "delay_changes",
            "peak_offset_m",
        )
        if key in result
    }


def check_recovery(task):
    root, (name, backend), (index, scenario) = task
    folder = root / backend / str(index)
    recovery.trial(name, backend, scenario, False, folder, adaptive=True)
    result = audit(folder, scenario)
    if not result["recovered"]:
        raise ValueError(f"Recovery failed in {folder}")
    return result


def pair(task):
    root, (name, backend), (index, scenario) = task
    folder = root / backend / str(index)
    row = {"backend": backend, "index": index, "scenario": scenario.describe()}
    for arm in ("baseline", "predictive", "adaptive"):
        recovery.trial(
            name,
            backend,
            scenario,
            False,
            folder / arm,
            predict=arm == "predictive",
            adaptive=arm == "adaptive",
        )
        row[arm] = audit(folder / arm, scenario)
    print(
        backend,
        index,
        *(row[arm]["recovered"] for arm in ("baseline", "predictive", "adaptive")),
        flush=True,
    )
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--replay", action="store_true")
    parser.add_argument("--nominal", action="store_true", help="Run both 50-step checks")
    parser.add_argument(
        "--regression",
        action="store_true",
        help="Require recovery in the five former failures on both backends",
    )
    args = parser.parse_args()
    root = prepare(args.out)
    if args.nominal:
        for name, backend in LITE:
            result = recovery.trial(
                name, backend, None, False, root / backend, steps=50, adaptive=True
            )
            if not result["passed"] or result["estimated_delay"] != 0:
                raise ValueError(f"Nominal walk failed on {backend}")
        return
    if args.regression:
        cases = [
            (i, s)
            for i, s in enumerate(confirmation_scenarios())
            if i in (1, 5, 7, 8, 15)
        ]
        with ProcessPoolExecutor(args.jobs) as pool:
            list(pool.map(check_recovery, product([root], LITE, cases)))
        return
    scenarios = confirmation_scenarios() if args.replay else held_out()
    tasks = product([root], LITE, enumerate(scenarios))
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(pair, tasks))
    (root / "results.json").write_text(
        json.dumps(
            {
                "environment": environment(),
                "seed": 160091 if args.replay else 160211,
                "pairs": rows,
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
