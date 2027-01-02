"""Audit all 28 walk-v1 traces from a local run or an unpacked release."""

import argparse
import copy
import json
from pathlib import Path

import numpy as np

from humanoid_pc.run_diff import assess, compare
from humanoid_pc.walk_suite import CASES, FIELDS, TICKS, summarize


def verify(folder):
    report = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    # Check the protocol, key set and finite values before resolving any paths.
    assess(report, report)
    if len(report["trials"]) != 28:
        raise ValueError("Expected the full two-model, two-backend, seven-case matrix")
    count = 0
    for row in report["trials"]:
        path = folder / row["model"] / row["backend"] / row["case"]
        if json.loads((path / "summary.json").read_text(encoding="utf-8")) != row:
            raise ValueError(f"Summary mismatch in {path}")
        trace = path / "trace.csv"
        with trace.open(encoding="utf-8") as f:
            if f.readline().strip().split(",") != FIELDS:
                raise ValueError(f"Unexpected columns in {trace}")
            data = np.loadtxt(f, delimiter=",", ndmin=2)
        n = row["samples"]
        if data.shape != (n, len(FIELDS)) or not np.isfinite(data).all():
            raise ValueError(f"Invalid samples in {trace}")
        series = dict(zip(FIELDS, data.T, strict=True))
        ticks = np.arange(n)
        np.testing.assert_allclose(
            series["time_s"], (ticks + 1) / 500, rtol=0, atol=1e-9
        )
        direction = {"push-left": 1, "push-right": -1}.get(row["case"], 0)
        pulse = (ticks >= 2300) & (ticks < 2350)
        np.testing.assert_allclose(
            series["push_y_n"], direction * 0.025 * row["weight_n"] * pulse
        )
        delay = {"delay-2ms": 1, "delay-6ms": 3}.get(row["case"], 0)
        expected = np.pad(series["command_norm_nm"], (delay, 0))[:n]
        np.testing.assert_array_equal(series["dispatched_norm_nm"], expected)
        if n < TICKS and not row["stop_reason"]:
            raise ValueError(f"Missing stop reason in {trace}")
        metrics = summarize(
            data,
            row["height_m"],
            row["weight_n"],
            row["joint_count"],
            CASES[row["case"]],
            row["stop_reason"],
        )
        for field, value in metrics.items():
            if isinstance(value, float):
                np.testing.assert_allclose(row[field], value, atol=1e-10, rtol=1e-9)
            elif json.loads(json.dumps(value)) != row[field]:
                raise ValueError(f"{field} differs in {trace}")
        count += n
    print(
        f"Verified all 28 traces ({count:,} samples), timing, pushes, delays and measured outcomes."
    )


def compare_reference(folder, out):
    reference = Path(__file__).resolve().parents[1] / "docs/benchmarks/walk-v1.json"
    original = json.loads(reference.read_text())
    candidate = json.loads((folder / "summary.json").read_text())
    # v1.3 selects the 12 portable columns from the longer walk-v1 trace.
    # Allow only this reviewed fixture change and keep the v1.2 reference intact.
    reviewed = copy.copy(original["fixture"])
    reviewed["humanoid_pc.walk_suite"] = (
        "6bfc8b5219efe7e9a504127eafb3582bf4881e70fab3e4cea799a9cbb092d25a"
    )
    # v1.4 adds an optional telemetry recorder and opt-in queue initialization.
    # The walk-v1 entry point still uses the original zero-filled queue.
    instrumented = {
        **reviewed,
        "humanoid_pc.walk_suite": "bcc8a405cf98ae5357104855d9a65c8863ad3bfbfb417c5622235274930938d5",
    }
    # v1.7 adds an opt-in controller factory. The default walker and scoring
    # path are unchanged. Profile changes remain disallowed below.
    selectable = {
        **instrumented,
        "humanoid_pc.walk_suite": "518e3ad037d50b417a1ccaab74b23c9ea4170713f294eb471e4e6bbe1e12dcb4",
    }
    unified = {
        **selectable,
        "humanoid_pc.walk_suite": "77103fa017f36aaf2836e0c0ed5a87e88ca6462f631727d8ed4e0dfe0557ec88",
    }
    if candidate["fixture"] not in (
        original["fixture"],
        reviewed,
        instrumented,
        selectable,
        unified,
    ):
        raise ValueError("Unreviewed simulation or measurement fixture")
    diff = compare(reference, folder, out, allow_input_changes=True)
    if any(
        change != "Simulation or measurement code changed"
        for change in diff["input_changes"]
    ):
        raise ValueError("Model or profile changed")
    print(f"{diff['regressions']} regressions in {len(diff['comparisons'])} cases")
    return int(diff["regressions"] > 0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument(
        "--compare", type=Path, help="Write the reference comparison here"
    )
    args = parser.parse_args()
    verify(args.folder)
    if args.compare:
        raise SystemExit(compare_reference(args.folder, args.compare))
