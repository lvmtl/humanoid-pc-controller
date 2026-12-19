"""Verify a body-twist trial from measured contacts and floating-base poses."""

import numpy as np

from .omni import OmniWalk, ankle, rotation
from .standing import DT, SIDES
from .walk_report import measure_steps, run_trial


def sole_gap(feet, headings):
    """Separating-axis clearance of the two horizontal sole rectangles."""
    axes = []
    for yaw in headings:
        c, s = np.cos(yaw), np.sin(yaw)
        axes.extend([np.column_stack([c, s]), np.column_stack([-s, c])])
    gaps = []
    for axis in axes:
        separation = abs(np.sum((feet[0] - feet[1]) * axis, axis=1))
        extent = sum(
            width * abs(np.sum(axis * direction, axis=1))
            for width, direction in zip((0.112, 0.058, 0.112, 0.058), axes, strict=True)
        )
        gaps.append(separation - extent)
    return np.max(gaps, axis=0)


def evaluate(rows, plan, weight):
    def col(key):
        return np.array([r[key] for r in rows])

    forces, feet, events = measure_steps(rows, weight)
    gap = float(sole_gap(feet, [col(k + "_yaw_rad") for k in SIDES]).min())
    last = slice(-round(2 / DT), None)
    yaw = np.unwrap(col("base_yaw_rad"))
    # The twist origin is the ankle midpoint in neutral stance. Remove the
    # rotating pelvis offset before comparing an in-place turn with the goal.
    base = np.column_stack([col("base_x_m"), col("base_y_m")])
    origin = base - 0.034 * np.column_stack([np.cos(yaw), np.sin(yaw)])
    pose = np.r_[origin[last].mean(axis=0), yaw[last].mean()]
    error = pose - plan.goal
    for event, target in zip(events, plan.targets, strict=False):
        j = SIDES.index(event["foot"])
        idx = round(event["contact_s"] / DT) - 1
        center = ankle(target, j) + 0.044 * rotation(target[2])[:, 0]
        event["placement_error_m"] = float(np.linalg.norm(feet[j][idx] - center))
        event["heading_error_rad"] = abs(rows[idx][SIDES[j] + "_yaw_rad"] - target[2])
    zmp = float(
        np.sqrt(
            np.mean(
                sum(
                    (col("zmp_" + a + "_m") - col("ref_" + a + "_m")) ** 2 for a in "xy"
                )
            )
        )
    )
    drift = float(np.linalg.norm(np.ptp(origin[last], axis=0)))
    checks = {
        "sole_clearance": gap > 0,
        "steps": len(events) == plan.count,
        "alternation": all(
            e["foot"] == SIDES[i % 2]
            and (not i or events[i - 1]["contact_s"] < e["start_s"])
            for i, e in enumerate(events)
        ),
        "placement": all(
            e.get("placement_error_m", np.inf) < 0.025
            and e.get("heading_error_rad", np.inf) < 0.06
            for e in events
        ),
        "support": all(
            e["air_s"] > 0.3
            and e["stance_drift_m"] < 0.005
            and e["zmp_margin_m"] > 0.003
            for e in events
        ),
        "balance": not col("other_contact").any()
        and col("tilt_deg").max() < 5
        and zmp < 0.035,
        "position": np.linalg.norm(error[:2]) < 0.015,
        "heading": abs(error[2]) < 0.04,
        "stop": drift < 0.003
        and np.ptp(yaw[last]) < 0.005
        and col("speed_m_s")[last].max() < 0.02
        and col("tilt_deg")[last].max() < 1
        and np.all(col("phase")[last] == "stand"),
        "double_support": forces[last].min() > 0.25 * weight
        and abs(forces[last].sum(axis=1).mean() / weight - 1) < 0.02,
    }
    return {
        "min_sole_gap_m": gap,
        "passed": all(checks.values()),
        "checks": {k: bool(v) for k, v in checks.items()},
        "target_xyyaw": plan.goal.tolist(),
        "measured_xyyaw": pose.tolist(),
        "measured_steps": len(events),
        "events": events,
        "max_tilt_deg": float(col("tilt_deg").max()),
        "zmp_rmse_m": zmp,
        "last_2s_drift_m": drift,
    }


def run_omni(out, commands, backend="mujoco", viewer=False):
    session = OmniWalk(commands, backend)
    return run_trial(session, out, viewer, session.plan.commands, evaluate, "omni")
