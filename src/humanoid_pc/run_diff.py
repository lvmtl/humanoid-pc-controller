"""Pair walk-v1 experiments by identity and detect controller regressions."""

import itertools
import json
import math
import re
from pathlib import Path

from .sweep import KEY, METRICS, prepare, table
from .walk_suite import BACKENDS, CASES, DT, PROTOCOL, ROBOTS, TICKS, write_json

# Engineering deadbands in SI units (tilt in degrees). Positive direction
# means increasing values are worse. Never compare raw distances across robots.
LIMITS = {
    "peak_tilt_deg": (1, 0.25),
    "tracking_rmse_rad": (1, 0.002),
    "foot_slip_m": (1, 0.005),
    "saturation_fraction": (1, 0.01),
    "min_margin_rad": (-1, 0.01),
    "final_speed_m_s": (1, 0.005),
    "travel_error": (1, 0.05),
}


def _read(path):
    path = Path(path)
    if path.is_dir():
        path = path / "summary.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or data.get("protocol") != PROTOCOL:
        raise ValueError(f"{path}: incompatible walk-v1 protocol")
    return data


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _digest(value):
    return (
        isinstance(value, str) and re.fullmatch(r"[0-9a-fA-F]{64}", value) is not None
    )


def _index(data):
    """Require exactly the declared Cartesian product, independent of row order."""
    for key in ("controller", "environment", "fixture"):
        if not isinstance(data[key], dict) or not data[key]:
            raise ValueError(f"Missing {key} metadata")
    controller = data["controller"]
    if (
        not isinstance(controller["revision"], str)
        or not controller["revision"]
        or not _digest(controller["sha256"])
        or not _number(controller["kp_scale"])
        or controller["kp_scale"] <= 0
        or not data["environment"]["mujoco"]
    ):
        raise ValueError("Invalid controller or simulator metadata")
    selection = data["selection"]
    for name, allowed in zip(KEY, (ROBOTS, BACKENDS, CASES), strict=True):
        values = selection[name]
        if (
            not values
            or not set(values) <= set(allowed)
            or len(values) != len(set(values))
        ):
            raise ValueError(f"Invalid {name} selection")
    expected = set(itertools.product(*(selection[k] for k in KEY)))
    index = {}
    for row in data["trials"]:
        key = tuple(row[k] for k in KEY)
        if key in index:
            raise ValueError(f"Duplicate trial {key}")
        if key not in expected or row["settings"] != PROTOCOL["cases"][key[2]]:
            raise ValueError(f"Unexpected trial or case settings {key}")
        if row["status"] not in ("PASS", "FAIL", "STOPPED"):
            raise ValueError(f"Cannot compare a trial with a runtime error {key}")
        if (
            row["passed"] is not (row["status"] == "PASS")
            or not isinstance(row["checks"], dict)
            or not {"complete", "alternating_steps", "upright", "stopped", "forward"}
            <= row["checks"].keys()
            or any(type(v) is not bool for v in row["checks"].values())
            or all(row["checks"].values()) != row["passed"]
        ):
            raise ValueError(f"Inconsistent acceptance checks {key}")
        if (
            type(row["samples"]) is not int
            or not 0 < row["samples"] <= TICKS
            or (row["status"] != "STOPPED" and row["samples"] != TICKS)
        ):
            raise ValueError(f"Incomplete trial {key}")
        if not all(_number(row[k]) for k in (*METRICS, "step_count", "duration_s")):
            raise ValueError(f"Missing or non-finite measurements {key}")
        if (
            type(row["step_count"]) is not int
            or not 0 <= row["step_count"] <= row["samples"]
            or (row["checks"]["alternating_steps"] and row["step_count"] != 4)
            or row["checks"]["complete"] != (row["samples"] == TICKS)
            or not 0 <= row["saturation_fraction"] <= 1
            or not 0 <= row["peak_tilt_deg"] <= 180
            or min(
                row[k]
                for k in (
                    "foot_slip_m",
                    "support_drift_m",
                    "tracking_rmse_rad",
                    "final_speed_m_s",
                )
            )
            < 0
        ):
            raise ValueError(f"Invalid walking measurements {key}")
        if not math.isclose(row["duration_s"], row["samples"] * DT):
            raise ValueError(f"Sample count and duration disagree {key}")
        if (row["passed"] and row["first_failure_s"] is not None) or (
            not row["passed"]
            and (
                not _number(row["first_failure_s"])
                or not DT <= row["first_failure_s"] <= row["duration_s"] + 1e-9
            )
        ):
            raise ValueError(f"Invalid first failure time {key}")
        if not _digest(row["asset_sha256"]) or not row["profile"]:
            raise ValueError(f"Missing model fingerprint or profile {key}")
        index[key] = row
    if set(index) != expected:
        raise ValueError(f"Missing trials {sorted(expected - set(index))}")
    return index


def _pair(a, b):
    before, after = a["status"], b["status"]
    worse, better = [], []
    deltas = {k: b[k] - a[k] for k in (*METRICS, "step_count", "duration_s")}
    deltas["travel_error"] = abs(b["travel_ratio"] - 1) - abs(a["travel_ratio"] - 1)
    ranks = {"STOPPED": 0, "FAIL": 1, "PASS": 2}
    if ranks[before] != ranks[after]:
        (worse if ranks[before] > ranks[after] else better).append("outcome")
    elif before == "STOPPED":
        # Different run lengths bias aggregated metrics such as cumulative slip.
        if abs(deltas["duration_s"]) > 0.1:
            (worse if deltas["duration_s"] < 0 else better).append("time_to_stop")
    else:
        for metric, (sign, limit) in LIMITS.items():
            if abs(deltas[metric]) > limit:
                (worse if sign * deltas[metric] > 0 else better).append(metric)
    if not a["passed"] and not b["passed"]:
        if deltas["step_count"]:
            (worse if deltas["step_count"] < 0 else better).append("step_count")
        dt = b["first_failure_s"] - a["first_failure_s"]
        if abs(dt) > 0.1:
            (worse if dt < 0 else better).append("first_failure_s")
    verdict = "REGRESSION" if worse else "IMPROVED" if better else "STABLE"
    return {
        **{k: a[k] for k in KEY},
        "before": before,
        "after": after,
        "verdict": verdict,
        "regressed": worse,
        "improved": better,
        "baseline_failure_s": a["first_failure_s"],
        "candidate_failure_s": b["first_failure_s"],
        "delta": deltas,
    }


def assess(baseline, candidate, *, allow_input_changes=False):
    """Compare manifests without running code from either report."""
    if baseline["protocol"] != PROTOCOL or candidate["protocol"] != PROTOCOL:
        raise ValueError("Incompatible walk-v1 protocol")
    left, right = _index(baseline), _index(candidate)
    if left.keys() != right.keys():
        raise ValueError(
            "Different trial sets. Use the same model, backend and case filters."
        )
    if baseline["environment"]["mujoco"] != candidate["environment"]["mujoco"]:
        raise ValueError(
            "MuJoCo versions differ. Re-run both controllers with the same engine."
        )
    changes = []
    if baseline["fixture"] != candidate["fixture"]:
        changes.append("Simulation or measurement code changed")
    comparisons = []
    for key, a in left.items():
        b = right[key]
        for name in ("asset_sha256", "profile"):
            if a[name] != b[name]:
                changes.append(f"{'/'.join(key)} changed {name}")
        comparisons.append(_pair(a, b))
    if changes and not allow_input_changes:
        raise ValueError(
            f"{changes[0]}. Review inputs before using --allow-input-changes."
        )
    return {
        "protocol": PROTOCOL,
        "baseline": baseline["controller"],
        "candidate": candidate["controller"],
        "environments": [baseline["environment"], candidate["environment"]],
        "input_changes": changes,
        "thresholds": {k: v[1] for k, v in LIMITS.items()},
        "regressions": sum(c["verdict"] == "REGRESSION" for c in comparisons),
        "improvements": sum(c["verdict"] == "IMPROVED" for c in comparisons),
        "comparisons": comparisons,
    }


def compare(baseline, candidate, out, *, allow_input_changes=False):
    try:
        diff = assess(
            _read(baseline), _read(candidate), allow_input_changes=allow_input_changes
        )
    except (KeyError, TypeError, AttributeError, OverflowError) as exc:
        raise ValueError(f"Malformed walk-v1 report: {exc}") from exc
    out = prepare(out)
    write_json(out / "diff.json", diff)
    rows = diff["comparisons"]
    fields = (
        *KEY,
        "before",
        "after",
        "verdict",
        "regressed",
        "improved",
        "baseline_failure_s",
        "candidate_failure_s",
        *("delta_" + key for key in rows[0]["delta"]),
    )
    lines = [
        "# Walking controller comparison",
        "",
        f"**{diff['regressions']} regressions · {diff['improvements']} improvements · {len(rows)} matched cases**",
        "",
        "All changes are candidate minus baseline. Deltas for interrupted trials cover different durations.",
        "",
    ]
    for side in ("baseline", "candidate"):
        c = diff[side]
        lines.append(
            f"- {side.title()} `{c['revision']}` · source `{c['sha256'][:12]}` · Kp × {c['kp_scale']:g}"
        )
    if diff["input_changes"]:
        lines += [
            "",
            "## Input changes",
            "",
            *("- " + c for c in diff["input_changes"]),
        ]
    if diff["environments"][0] != diff["environments"][1]:
        lines += [
            "",
            "Review the runtime differences in `diff.json` before attributing changes to the controller.",
        ]
    lines += [
        "",
        "| Model | Backend | Case | Before | After | Verdict | Tilt Δ (deg) | RMSE Δ (mrad) | Slip Δ (mm) | Changes |",
        "| --- | --- | --- | --- | --- | --- | ---: | ---: | ---: | --- |",
    ]
    csv_rows = []
    for row in rows:
        d = row["delta"]
        changes = [
            f"{field} {key}"
            for field in ("regressed", "improved")
            for key in row[field]
        ]
        lines.append(
            f"| {row['model']} | {row['backend']} | {row['case']} | {row['before']} | {row['after']} | "
            f"{row['verdict']} | {d['peak_tilt_deg']:+.3f} | {d['tracking_rmse_rad'] * 1000:+.2f} | "
            f"{d['foot_slip_m'] * 1000:+.2f} | {', '.join(changes) or '–'} |"
        )
        csv_rows.append(
            {
                **row,
                "regressed": ", ".join(row["regressed"]),
                "improved": ", ".join(row["improved"]),
                **{"delta_" + k: v for k, v in d.items()},
            }
        )
    table(out / "diff.csv", fields, csv_rows)
    (out / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return diff
