"""Independent paired Lite confirmation for known torque delays."""

import argparse
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path

from audit_recovery import audit_trial, read
from recovery_pairs import LITE, recorded_scenarios, recovery

from humanoid_pc.sweep import environment, prepare


def confirmation_scenarios():
    path = (
        Path(__file__).resolve().parents[1]
        / "docs/benchmarks/predictive-scenarios.json"
    )
    content = path.read_bytes()
    if (
        hashlib.sha256(content).hexdigest()
        != "ae5eadcd67d7a669ea645a6a9008f48ebbd8a00888b2a242c3a39dcab31820d5"
    ):
        raise ValueError("Confirmation scenarios changed")
    return recorded_scenarios(json.loads(content))


def pair(task):
    root, (name, backend), (index, scenario) = task
    folder = root / backend / str(index)
    result = {"backend": backend, "index": index, "scenario": scenario.describe()}
    for arm in ("baseline", "predictive"):
        trial = recovery.trial(
            name, backend, scenario, False, folder / arm, predict=arm == "predictive"
        )
        summary = read(folder / arm / "summary.json")
        audit_trial(
            folder / arm,
            summary,
            scenario,
            {
                "deadline_ticks": recovery.DEADLINE,
                "budget_ticks": recovery.BUDGET,
                "pulse_ticks": recovery.PULSE,
            },
        )
        result[arm] = {
            key: trial[key]
            for key in (
                "recovered",
                "peak_tilt_deg",
                "push_ticks",
                "trace_sha256",
                "first_failure_s",
            )
        }
    print(
        backend,
        index,
        result["baseline"]["recovered"],
        result["predictive"]["recovered"],
        flush=True,
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=2)
    args = parser.parse_args()
    root = prepare(args.out)
    seed = 160091
    tasks = product([root], LITE, enumerate(confirmation_scenarios()))
    with ProcessPoolExecutor(args.jobs) as pool:
        rows = list(pool.map(pair, tasks))
    (root / "results.json").write_text(
        json.dumps(
            {
                "environment": environment(),
                "seed": seed,
                "pairs": rows,
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
