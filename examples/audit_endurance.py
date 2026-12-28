"""Reconstruct walking events from CSV without importing the controller."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

HEADER = "time_s,base_x_m,base_y_m,left_x_m,right_x_m,left_z_m,right_z_m,left_N,right_N,speed_m_s,tilt_deg,other_contact"


def audit(trace, report):
    with trace.open() as stream:
        if stream.readline().strip() != HEADER:
            raise ValueError(f"Unexpected columns in {trace}")
        data = np.loadtxt(stream, delimiter=",", ndmin=2)
    count = len(data)
    if (
        data.shape != (count, 12)
        or not count
        or not np.isfinite(data).all()
        or np.any(data[:, 7:11] < 0)
        or np.any(data[:, 10] > 180)
        or np.any(data[:-1, 10] > 15)
        or not np.isin(data[:, 11], [0, 1]).all()
        or not np.allclose(data[:, 0], np.arange(1, count + 1) / 500, atol=1e-7, rtol=0)
    ):
        raise ValueError(f"Invalid trace {trace}")
    weight, height = report["weight_N"], report["initial_height_m"]
    steps = report["requested_steps"]
    if (
        type(steps) is not int
        or steps not in range(2, 101, 2)
        or not np.isfinite([weight, height]).all()
        or min(weight, height) <= 0
        or count > 3500 + 2250 * steps
        or report["timestep_s"] != 0.002
        or report["simulated_s"] != count * 0.002
    ):
        raise ValueError(f"Invalid trial metadata for {trace}")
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
                events.append(
                    [data[start, 0], side, data[tick, 3 + side] - data[start, 3 + side]]
                )
            start = None
    events.sort()
    hold = data[-500:]
    checks = {
        "complete": count == 3500 + 2250 * steps,
        "alternating_steps": [event[1] for event in events] == [0, 1] * (steps // 2),
        "forward": hold[:, 1].mean() - data[0, 1] > height * 0.04 * (steps - 1) / 3,
        "upright": np.all(data[:, 10] < 5) and np.all(data[:, 11] == 0),
        "stopped": count >= 500
        and np.all(hold[:, 7:9] > weight * 0.2)
        and np.all(hold[:, 9] < 0.02),
    }
    bad = (data[:, 10] >= 5) | (data[:, 11] != 0)
    upright = data[bad, 0][0] if bad.any() else None
    if checks["complete"]:
        bad[-500:] |= (hold[:, 9] >= 0.02) | (hold[:, 7:9] <= weight * 0.2).any(axis=1)
    passed = all(checks.values())
    first = None if passed else data[bad.argmax() if bad.any() else -1, 0]
    stop = "tilt" if data[-1, 10] > 15 else None
    status = "PASS" if passed else "STOPPED" if stop else "FAIL"
    if not checks["complete"] and not stop:
        raise ValueError(f"Truncated trial {trace}")
    lateral = data[:, 2] - data[0, 2]
    if (
        report["first_upright_failure_s"] != upright
        or report.get("first_failure_s", first) != first
        or report.get("stop_reason", stop) != stop
        or report.get("status", status) != status
        or report["distance_m"] != hold[:, 1].mean() - data[0, 1]
        or report["final_speed_m_s"] != hold[:, 9].max()
        or report["peak_lateral_m"] != np.abs(lateral).max()
        or report["final_lateral_m"] != lateral[-1]
        or checks != report["checks"]
        or all(checks.values()) != report["passed"]
        or events != report["steps"]
        or count != report["samples"]
        or max(data[:, 10]) != report["peak_tilt_deg"]
    ):
        raise ValueError(f"Audit mismatch for {trace}")
    return hashlib.sha256(trace.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--check", type=Path, help="Compare with a published manifest")
    args = parser.parse_args()
    trials = []
    matrices = sorted(args.root.glob("*/matrix.json"))
    if (args.root / "matrix.json").exists():
        matrices.append(args.root / "matrix.json")
    for matrix in matrices:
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
    if args.check and json.loads(args.check.read_text())["trials"] != trials:
        parser.error("Audited trials differ from the manifest")
    print(json.dumps(trials, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
