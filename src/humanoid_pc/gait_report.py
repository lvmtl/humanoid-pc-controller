"""Free-base trials using measured sole positions, loads and contact ZMP."""

import csv
import json
import time
from contextlib import nullcontext
from math import acos, degrees
from pathlib import Path

import numpy as np

from .gait import STEP, Gait
from .standing import DT, SIDES


def observe(s):
    forces, zmp, other = s.contacts()
    if zmp is None:
        raise RuntimeError("lost ground support")
    d = s.d
    row = {
        "time_s": float(d.time),
        "base_x_m": float(d.qpos[0]),
        "base_z_m": float(d.qpos[2]),
        "speed_m_s": float(np.linalg.norm(d.qvel[:3])),
        "tilt_deg": degrees(acos(np.clip(d.xmat[s.body, 8], -1, 1))),
        "other_contact": int(other),
        "peak_torque_Nm": float(abs(d.ctrl).max()),
    }
    for key, xy in (("com", s.com), ("zmp", zmp), ("goal", s.zmp_goal)):
        row[key + "_x_m"], row[key + "_y_m"] = map(float, xy[:2])
    clearance = s.clearance()
    for i, side in enumerate(SIDES):
        g = s.soles[i]
        local = d.geom_xmat[g].reshape(3, 3).T @ (
            np.r_[zmp, 0.0] - d.site_xpos[s.centers[i]]
        )
        row[side + "_zmp_margin_m"] = float(min(s.m.geom_size[g, :2] - abs(local[:2])))
        row[side + "_N"] = float(forces[i])
        row[side + "_clear_m"] = float(clearance[i])
        row[side + "_x_m"], row[side + "_y_m"] = map(
            float, d.site_xpos[s.centers[i], :2]
        )
    return row


def longest(mask):
    """Inclusive start and exclusive end of the longest continuous valid interval."""
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False].astype(int)))
    if not len(edges):
        return 0, 0
    intervals = edges.reshape(-1, 2)
    return tuple(intervals[np.argmax(intervals[:, 1] - intervals[:, 0])])


def evaluate(rows, mode, weight):
    def col(k):
        return np.array([r[k] for r in rows])

    def xy(key):
        return np.column_stack([col(key + "_x_m"), col(key + "_y_m")])

    forces = np.column_stack([col(k + "_N") for k in SIDES])
    feet = [xy(k) for k in SIDES]
    zmp = xy("zmp")
    com = xy("com")
    final = slice(-500, None)
    checks = {
        "only_feet": not col("other_contact").any(),
        "upright": max(col("tilt_deg")) < 5 and min(col("base_z_m")) > 0.60,
        "final_rest": max(col("speed_m_s")[final]) < 0.025
        and max(col("tilt_deg")[final]) < 1.0,
        "double_support": np.min(forces[final]) > weight * 0.25
        and abs(np.mean(forces[final].sum(axis=1)) - weight) < weight * 0.02,
        "weight_right": com[:, 1].min() < -0.05,
        "weight_centered": abs(com[final, 1].mean()) < 0.01,
    }
    if mode == "march":
        checks["weight_left"] = com[:, 1].max() > 0.05
    result = {
        "mode": mode,
        "steps": len(rows),
        "weight_N": float(weight),
        "peak_tilt_deg": float(max(col("tilt_deg"))),
        "com_y_range_m": [float(com[:, 1].min()), float(com[:, 1].max())],
        "zmp_rmse_m": float(np.sqrt(np.mean(np.sum((zmp - xy("goal")) ** 2, axis=1)))),
        "base_advance_m": float(col("base_x_m")[final].mean() - col("base_x_m")[0]),
        "final_load_N": forces[final].mean(axis=0).tolist(),
    }
    checks["zmp_tracking"] = result["zmp_rmse_m"] < 0.03
    for i, side in enumerate(SIDES):
        clear = col(side + "_clear_m")
        start, end = longest(
            (clear > 0.01) & (forces[:, i] < 1.0) & (forces[:, 1 - i] > 0.9 * weight)
        )
        motion = feet[i][final].mean(axis=0) - feet[i][0]
        expected = STEP if mode == "step" and i == 0 else 0.0
        checks[side + "_placement"] = np.linalg.norm(motion - [expected, 0]) < 0.01
        stats = {
            "advance_m": float(motion[0]),
            "peak_clearance_m": float(max(0, max(clear))),
            "continuous_air_s": float((end - start) * DT),
        }
        if i == 0 or mode == "march":
            interval = slice(start, end)
            support = feet[1 - i][interval]
            drift = np.linalg.norm(support - support[:1], axis=1)
            stats["stance_drift_m"] = float(max(drift, default=0))
            stats["liftoff_s"] = float(start * DT)
            stats["end_s"] = float(end * DT)
            checks[side + "_swing"] = (
                stats["continuous_air_s"] > (2.4 if mode == "hold" else 0.6)
                and max(clear) > 0.04
            )
            checks[side + "_stance"] = stats["stance_drift_m"] < 0.004
            if end > start:
                stats["stance_zmp_margin_m"] = float(
                    min(col(SIDES[1 - i] + "_zmp_margin_m")[interval])
                )
                checks[side + "_zmp"] = stats["stance_zmp_margin_m"] > 0.005
                stats["air_advance_m"] = float(feet[i][end - 1, 0] - feet[i][start, 0])
                if mode == "step":
                    checks["forward_in_air"] = stats["air_advance_m"] > 0.115
        result[side] = stats
    if mode == "step":
        checks["body_forward"] = result["base_advance_m"] > 0.05
        checks["right_planted"] = (
            np.max(np.linalg.norm(feet[1] - feet[1][0], axis=1)) < 0.004
            and min(forces[:, 1]) > 20
        )
    if mode == "march":
        checks["alternating"] = result["left"]["end_s"] < result["right"]["liftoff_s"]
    result["checks"] = {k: bool(v) for k, v in checks.items()}
    result["passed"] = all(result["checks"].values())
    return result


def run_gait(mode, backend, out, viewer=False):
    rows = []
    with Gait(mode, backend) as s:
        ctx = nullcontext()
        if viewer:
            import mujoco.viewer

            ctx = mujoco.viewer.launch_passive(s.m, s.d)
        with ctx as window:
            if window:
                window.cam.type = s.plant.mj.mjtCamera.mjCAMERA_FIXED
                window.cam.fixedcamid = 0
            start = time.monotonic()
            for i in range(round(s.duration / DT)):
                if window and not window.is_running():
                    raise RuntimeError("incomplete trial")
                s.step()
                rows.append(observe(s))
                if window and i % 8 == 0:
                    window.sync()
                    time.sleep(max(0, start + s.d.time - time.monotonic()))
    report = dict(evaluate(rows, mode, s.weight), backend=backend)
    if s.manager:
        report["can"] = s.manager.diagnostics()
    out = Path(out)
    out.mkdir(exist_ok=True, parents=True)
    with (out / "gait.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    (out / "summary.json").write_text(
        json.dumps(report, indent=2, allow_nan=False), encoding="utf8"
    )
    template = Path(__file__).with_name("assets") / "gait.html"
    payload = json.dumps(
        {
            "rows": [{k: round(v, 7) for k, v in row.items()} for row in rows],
            "report": report,
        },
        separators=(",", ":"),
        allow_nan=False,
    ).replace("<", "\\u003c")
    (out / "index.html").write_text(
        template.read_text(encoding="utf8").replace("__PAYLOAD__", payload),
        encoding="utf8",
    )
    return report
