"""Inspect the measured steps before a violation and the last five seconds."""

import argparse
import csv
import hashlib
import json
from pathlib import Path

CHECKS = {
    "drive_trip": "Check the named motor's velocity range, gear ratio and delayed commands.",
    "tilt": "Inspect load transfer and lateral CoM error before the tilt crossing.",
    "non_foot_contact": "Inspect collision shapes and the contacting body.",
    "final_support_or_speed": "Check the settled foot loads and residual base velocity.",
    "step_sequence_or_travel": "Check touchdown timing, foot travel and the requested stride.",
}


def diagnose(folder):
    report = json.loads((folder / "summary.json").read_text())
    info = report["diagnostics"]
    failure = info["first_failure"]
    if failure:
        cause = report.get("first_violation")
        if cause is None:
            cause = (
                "tilt"
                if failure["tilt_deg"] >= 5
                else "non_foot_contact"
                if not report["checks"]["upright"]
                else "final_support_or_speed"
                if not report["checks"]["stopped"]
                else "step_sequence_or_travel"
            )
        print(
            f"First violation {cause} at {failure['time_s']:.3f} s, step {failure['step']} {failure['phase']}"
        )
        print(
            f"Largest tracking error {failure['worst_joint']} {failure['max_error_rad']:.4f} rad"
        )
        print(CHECKS[cause])
        if report["stop_reason"]:
            print(
                f"Stop at {info['final_window_s'][1]:.3f} s | {report['stop_reason']}"
            )
    else:
        print("All acceptance checks passed.")
    for name, event in info["events"].items():
        print(
            f"{event['time_s']:.3f} s | {name} | {event.get('joint', event['worst_joint'])}"
        )
    trace = folder / "diagnostics.csv"
    with trace.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != info["sha256"]:
            raise ValueError("Diagnostics digest mismatch")
    windows = []
    if failure:
        prior = info["preceding_steps"]
        windows.append(("Before failure", prior["start_s"], prior["end_s"]))
    windows.append(("Final five seconds", *info["final_window_s"]))
    indices = []
    for _, start, end in windows:
        begin, last = max(0, round(start * 500) - 1), round(end * 500) - 1
        indices.append([*range(begin, last, 125), last])
    needed = set().union(*indices)
    samples = {}
    with (folder / "trace.csv").open() as base, trace.open() as telemetry:
        for tick, pair in enumerate(
            zip(csv.DictReader(base), csv.DictReader(telemetry), strict=True)
        ):
            if tick in needed:
                samples[tick] = pair
    if samples.keys() != needed or max(needed) + 1 != report["samples"]:
        raise ValueError("Incomplete trace")
    for (title, start, end), ticks in zip(windows, indices, strict=True):
        print(f"\n{title} | {start:.3f}–{end:.3f} s")
        print(
            "time_s  step phase stance tilt_deg left_N right_N yaw_rad lateral_m worst_joint error_rad"
        )
        for tick in ticks:
            row, diag = samples[tick]
            print(
                f"{float(row['time_s']):.3f} {diag['step']} {diag['phase']} {diag['stance']} "
                f"{float(row['tilt_deg']):.3f} {float(row['left_N']):.1f} {float(row['right_N']):.1f} "
                f"{float(diag['yaw_rad']):.4f} {float(diag['lateral_error_m']):.4f} "
                f"{diag['worst_joint']} {float(diag['max_error_rad']):.4f}"
            )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    diagnose(parser.parse_args().folder)
