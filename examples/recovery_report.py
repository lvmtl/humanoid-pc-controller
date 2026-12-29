"""Render the recovery screen from the audited manifest without simulator imports."""

import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DOC = ROOT / "docs/recovery.md"
DATA = ROOT / "docs/benchmarks/recovery-v15.json"


def percentage(value):
    return f"{100 * value:+.1f}"


def render(data):
    rows = data["evaluation"]
    counts = data["counts"]
    if len(rows) != 150 or len(counts) != 5 or len(data["nominal"]) != 5:
        raise ValueError("Expected all five model and backend combinations")
    lines = [
        "| Profile | Backend | Baseline recovered | Gate recovered | Wins | Losses | Δ (pp) | 95% interval (pp) |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |",
    ]
    for key, stats in counts.items():
        model, backend = key.split("/")
        total = stats["pairs"]
        if total != 30:
            raise ValueError(f"Incomplete pairs for {key}")
        low, high = stats["interval"]
        a, b = stats["baseline"], stats["gate"]
        lines.append(
            f"| {model} | {backend} | {a['recovered']}/{total} | {b['recovered']}/{total} | "
            f"{stats['wins']} | {stats['losses']} | {percentage(stats['difference'])} | "
            f"[{percentage(low)}, {percentage(high)}] |"
        )
    lines.extend(
        [
            "",
            "## Stops and recovery times",
            "",
            "Each pair of values is baseline / gate. The timing median includes successful recoveries only.",
            "",
            "| Profile | Backend | Walks passed | Unrecovered | Before push | Tilt stops | Controlled stops | Median recovery (s) |",
            "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |",
        ]
    )
    for key, stats in counts.items():
        model, backend = key.split("/")
        cells = []
        for metric in (
            "passed",
            "unrecovered",
            "before_push",
            "tilt_stops",
            "controlled_stops",
            "median_recovery_s",
        ):
            values = [stats[arm][metric] for arm in ("baseline", "gate")]
            cells.append(
                " / ".join(
                    "—"
                    if value is None
                    else f"{value:.3f}"
                    if metric == "median_recovery_s"
                    else str(value)
                    for value in values
                )
            )
        lines.append(f"| {model} | {backend} | {' | '.join(cells)} |")
    lines.extend(
        [
            "",
            "## Gate timelines",
            "",
            "Times use the simulation clock. Each action lists the supporting foot and its measured load as a fraction of body weight. A pause followed by a resume can still end in a failed walk.",
            "",
            "| Profile | Backend | Case | Push scheduled (s) | Gate actions | Outcome | End (s) |",
            "| --- | --- | ---: | ---: | --- | --- | ---: |",
        ]
    )
    for pair in rows:
        gate = pair["gate"]
        if not gate["events"]:
            continue
        actions = []
        for event in gate["events"]:
            time = event["tick"] * data["protocol"]["dt_s"]
            foot = ("left", "right")[event["stance"]]
            actions.append(
                f"{time:.3f} {event['action']} {foot} {event['load_bw']:.3f}"
            )
        lines.append(
            f"| {pair['model']} | {pair['backend']} | {pair['index']:02} | "
            f"{gate['scenario']['time_s']:.3f} | {' → '.join(actions)} | {gate['status']} | {gate['duration_s']:.3f} |"
        )
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    report = render(json.loads(DATA.read_text()))
    original = DOC.read_text()
    before, rest = original.split("<!-- recovery:start -->")
    _, after = rest.split("<!-- recovery:end -->")
    updated = (
        before
        + "<!-- recovery:start -->\n"
        + report
        + "\n<!-- recovery:end -->"
        + after
    )
    if args.check:
        if original != updated:
            parser.error("Stale recovery report")
    else:
        DOC.write_text(updated)


if __name__ == "__main__":
    main()
