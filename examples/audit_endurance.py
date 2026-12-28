"""Reconstruct walking events from CSV without importing the controller."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def audit(trace, report):
    data = np.loadtxt(trace, delimiter=",", skiprows=1, ndmin=2)
    count = len(data)
    if (
        data.shape != (count, 12)
        or not count
        or not np.isfinite(data).all()
        or not np.allclose(data[:, 0], np.arange(1, count + 1) / 500, atol=1e-7, rtol=0)
    ):
        raise ValueError(f"Invalid trace {trace}")
    weight, height = report["weight_N"], report["initial_height_m"]
    steps = report["requested_steps"]
    events = []
    for side in (0, 1):
        load = data[:, 7 + side]
        unloaded = (load < 1) & (data[:, 8 - side] > weight * 0.8)
        start = None
        for tick, active in enumerate(unloaded):
            if active:
                if start is None:
                    start = tick
                continue
            if start is None:
                continue
            if (
                tick - start >= 100
                and np.any(load[tick : tick + 1000] >= weight * 0.2)
                and data[tick, 3 + side] - data[start, 3 + side] > height * 0.005
                and max(data[start:tick, 5 + side]) - data[start, 5 + side]
                > height * 0.01
            ):
                events.append((data[start, 0], side))
            start = None
    events.sort()
    hold = data[-500:]
    checks = {
        "complete": count == 3500 + 2250 * steps,
        "alternating_steps": [side for _, side in events] == [0, 1] * (steps // 2),
        "forward": hold[:, 1].mean() - data[0, 1] > height * 0.04 * (steps - 1) / 3,
        "upright": np.all(data[:, 10] < 5) and np.all(data[:, 11] == 0),
        "stopped": count >= 500
        and np.all(hold[:, 7:9] > weight * 0.2)
        and np.all(hold[:, 9] < 0.02),
    }
    if (
        checks != report["checks"]
        or all(checks.values()) != report["passed"]
        or events != [(t, side) for t, side, _ in report["steps"]]
        or count != report["samples"]
        or max(data[:, 10]) != report["peak_tilt_deg"]
    ):
        raise ValueError(f"Audit mismatch for {trace}")
    return hashlib.sha256(trace.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    args = parser.parse_args()
    trials = []
    for matrix in sorted(args.root.glob("*/matrix.json")):
        for row in json.loads(matrix.read_text()):
            folder = matrix.parent / f"{row['model']}-{row['backend']}"
            if "error" in row:
                raise RuntimeError(row)
            report = json.loads((folder / "summary.json").read_text())
            if any(row[k] != v for k, v in report.items()):
                raise ValueError(f"Matrix mismatch for {folder}")
            trials.append(
                dict(
                    row,
                    batch=matrix.parent.name,
                    trace_sha256=audit(folder / "trace.csv", report),
                )
            )
    if not trials:
        parser.error("no matrices found")
    print(json.dumps(trials, indent=2))


if __name__ == "__main__":
    main()
