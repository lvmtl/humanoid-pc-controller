"""Render the English Lite gain decision record from the audited results."""

import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "docs/benchmarks/lite-v14.json"
DOC = ROOT / "docs/lite-gains.md"


def render(data):
    short = data["short"]["trials"]
    long = data["endurance"]["trials"]
    groups = data["short"]["gains"]
    if len(short) != 56 or len(long) != 8:
        raise ValueError("Incomplete gain comparison")
    lines = [
        "| Group | KP | KD | Short passes | Regressions vs A | 50-step MuJoCo | 50-step virtual CAN |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for group, (kp, kd) in groups.items():
        rows = [r for r in short if r["group"] == group]
        runs = [r for r in long if r["group"] == group]
        if len(rows) != 14 or len(runs) != 2:
            raise ValueError(f"Missing results for {group}")
        passed = sum(r["passed"] for r in rows)
        regressions = sum(bool(r["regressed"]) for r in rows)
        steps = [len(r["steps"]) for r in runs]
        lines.append(
            f"| {group} | {kp:g} | {kd:g} | {passed}/14 | {regressions} | {steps[0]}/50 | {steps[1]}/50 |"
        )
    lines.extend(
        [
            "",
            "## Individual short trials",
            "",
            "Each cell shows the outcome and the measured step count. The comparison uses the same backend and case in group A.",
            "",
            "| Backend | Case | A | B | C | D |",
            "| --- | --- | --- | --- | --- | --- |",
        ]
    )
    for reference in short[:14]:
        backend, case = reference["backend"], reference["case"]
        rows = [r for r in short if (r["backend"], r["case"]) == (backend, case)]
        cells = [f"{r['status']} {r['step_count']}" for r in rows]
        lines.append(f"| {backend} | {case} | {' | '.join(cells)} |")
    lines.extend(
        [
            "",
            "## Delay experiments",
            "",
            "| Group | Backend | Case | Zero fill | First-command fill | Prediction |",
            "| --- | --- | --- | --- | --- | --- |",
        ]
    )
    for row in data["prefill"]["trials"]:
        key = tuple(row[k] for k in ("group", "backend", "case"))
        cells = []
        for experiment in ("short", "prefill", "predictive"):
            match = next(
                r
                for r in data[experiment]["trials"]
                if tuple(r[k] for k in ("group", "backend", "case")) == key
            )
            cells.append(f"{match['status']} {match['duration_s']:.3f} s")
        lines.append(f"| {' | '.join(key)} | {' | '.join(cells)} |")
    lines.extend(
        [
            "",
            "## Failure timelines",
            "",
            "Times are simulated seconds. The joint column identifies the largest absolute tracking error at the first violation. The drive event names the motor that exceeded its feedback range.",
            "",
            "| Group | Backend | Case | First | Step and phase | Stance | Joint | Stop | Event |",
            "| --- | --- | --- | ---: | --- | --- | --- | ---: | --- |",
        ]
    )
    for row in short + long:
        if row["passed"]:
            continue
        event = row["diagnostics"]["first_failure"]
        reason = row.get("first_violation", row["stop_reason"])
        if reason == "drive_trip":
            reason = row["stop_reason"].split(":")[0] + " feedback"
        stop = row.get("duration_s", row.get("simulated_s"))
        lines.append(
            f"| {row['group']} | {row['backend']} | {row.get('case', '50 steps')} | {event['time_s']:.3f} | {event['step']} {event['phase']} | {event['stance']} | {event['worst_joint']} | {stop:.3f} | {reason} |"
        )
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    report = render(json.loads(MANIFEST.read_text()))
    text = DOC.read_text()
    before, rest = text.split("<!-- lite:start -->")
    _, after = rest.split("<!-- lite:end -->")
    updated = before + "<!-- lite:start -->\n" + report + "\n<!-- lite:end -->" + after
    if args.check:
        if text != updated:
            parser.error("Stale Lite results")
    else:
        DOC.write_text(updated)


if __name__ == "__main__":
    main()
