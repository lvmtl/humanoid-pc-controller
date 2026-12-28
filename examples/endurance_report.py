"""Render the README and endurance tables from the audited release manifest."""

import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "docs/benchmarks/endurance-v13.json"
CASES = [
    ("OP3", "op3", "mujoco"),
    ("OP3", "op3", "virtual_can"),
    ("Lite candidate", "berkeley-lite-endurance", "mujoco"),
    ("Lite candidate", "berkeley-lite-endurance", "virtual_can"),
    ("G1", "g1", "mujoco"),
    ("Lite original", "berkeley-lite", "mujoco"),
    ("Lite original", "berkeley-lite", "virtual_can"),
]


def render(data):
    trials = data["trials"]
    table = [
        "| Profile | Backend | Steps in each run | Peak tilt (°) | Passed |",
        "| --- | --- | --- | ---: | ---: |",
    ]
    passed = 0
    for label, profile, backend in CASES:
        rows = [
            row
            for row in trials
            if row["backend"] == backend
            and (row["model"] if profile == "g1" else row["profile_id"]) == profile
        ]
        if len(rows) != 3 or len({row["batch"] for row in rows}) != 3:
            raise ValueError(f"Expected three batches for {label} {backend}")
        if any(
            row["requested_steps"] != 50 or row["heading_gain"] != 0 for row in rows
        ):
            raise ValueError("Expected 50 steps and zero heading gain")
        count = sum(row["passed"] for row in rows)
        if label != "Lite original":
            passed += count
        steps = ", ".join(str(len(row["steps"])) for row in rows)
        peak = max(row["peak_tilt_deg"] for row in rows)
        table.append(f"| {label} | {backend} | {steps} | {peak:.3f} | {count}/3 |")
    if len(trials) != 21:
        raise ValueError("Unexpected trial count")
    intro = f"**{passed}/15 nominal trials passed** in the 50-step simulation matrix. Each combination ran three times from a fresh process. Lite uses KP 4 and KD 0.25 in the candidate profile. The original gains (8, 0.35) are shown as controls."
    return intro + "\n\n" + "\n".join(table)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    report = render(json.loads(MANIFEST.read_text()))
    for file in ("README.md", "docs/endurance.md"):
        path = ROOT / file
        text = path.read_text()
        before, rest = text.split("<!-- endurance:start -->")
        _, after = rest.split("<!-- endurance:end -->")
        updated = (
            before
            + "<!-- endurance:start -->\n"
            + report
            + "\n<!-- endurance:end -->"
            + after
        )
        if args.check:
            if text != updated:
                parser.error(f"Stale results in {file}")
        else:
            path.write_text(updated)


if __name__ == "__main__":
    main()
