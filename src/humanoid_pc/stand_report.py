"""Reproducible standing trial. No state corrections are applied during rollout."""

import csv
import json
import time
from contextlib import nullcontext
from math import asin, atan2, degrees, hypot

import numpy as np

from .standing import DT, Stand


def margin(points, query):
    """Minimum signed edge distance of a planar convex hull. None for degenerate support."""
    points = sorted(set(points))

    def cross(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    def half(seq):
        hull = []
        for p in seq:
            while len(hull) > 1 and cross(hull[-2], hull[-1], p) <= 0:
                hull.pop()
            hull.append(p)
        return hull[:-1]

    hull = half(points) + half(reversed(points))
    if len(hull) < 3:
        return None
    return min(
        cross(a, b, query) / hypot(b[0] - a[0], b[1] - a[1])
        for a, b in zip(hull, hull[1:] + hull[:1], strict=True)
    )


def observe(s, push):
    force, points, other = s.support()
    com = s.com
    rot = s.d.xmat[s.body]
    return {
        "time_s": float(s.d.time),
        "base_z_m": float(s.d.qpos[2]),
        "com_x_m": float(com[0]),
        "com_y_m": float(com[1]),
        "com_z_m": float(com[2]),
        "left_N": float(force[0]),
        "right_N": float(force[1]),
        "nonfoot_contact": int(other),
        "margin_m": margin(points, com),
        "pitch_deg": degrees(asin(np.clip(-rot[6], -1, 1))),
        "roll_deg": degrees(atan2(rot[7], rot[8])),
        "imu_pitch_deg": degrees(s.imu.pitch),
        "imu_roll_deg": degrees(s.imu.roll),
        "imu_yaw_deg": degrees(s.imu.yaw),
        "push_N": push,
        "peak_torque_Nm": float(np.abs(s.d.ctrl).max()),
        "base_speed_m_s": float(np.linalg.norm(s.d.qvel[:3])),
    }


def summarize(rows, weight):
    settled = rows[-500:]
    active = rows[99:]

    def col(key, subset=settled):
        return np.array([r[key] for r in subset])

    load = col("left_N") + col("right_N")
    min_margin = min(
        (r["margin_m"] if r["margin_m"] is not None else -1.0) for r in active
    )
    min_force = min(min(r["left_N"], r["right_N"]) for r in active)
    final_tilt = max(abs(col("pitch_deg")).max(), abs(col("roll_deg")).max())
    start = rows[0]["base_z_m"]
    rise = col("base_z_m").mean() - start
    checks = {
        "rise": rise > 0.12,
        "both_feet_loaded": min_force > 5,
        "feet_only": not any(r["nonfoot_contact"] for r in rows),
        "positive_support_margin": min_margin > 0,
        "weight_supported": abs(load.mean() / weight - 1) < 0.02,
        "upright": final_tilt < 1.0,
        "stationary": col("base_speed_m_s").max() < 0.02,
    }
    return {
        "passed": all(checks.values()),
        "checks": {k: bool(v) for k, v in checks.items()},
        "steps": len(rows),
        "start_base_m": start,
        "final_base_mean_m": float(col("base_z_m").mean()),
        "rise_m": float(rise),
        "weight_N": float(weight),
        "left_mean_N": float(col("left_N").mean()),
        "right_mean_N": float(col("right_N").mean()),
        "min_foot_N": float(min_force),
        "min_margin_m": float(min_margin),
        "max_abs_pitch_deg": float(abs(col("pitch_deg", rows)).max()),
        "final_peak_tilt_deg": float(final_tilt),
        "imu_pitch_rmse_deg": float(
            np.mean((col("pitch_deg", rows) - col("imu_pitch_deg", rows)) ** 2) ** 0.5
        ),
        "peak_torque_Nm": float(max(r["peak_torque_Nm"] for r in rows)),
    }


def chart(rows, backend):
    panels = [
        ("Height / m", ["base_z_m", "com_z_m"]),
        ("Foot load / N", ["left_N", "right_N"]),
        ("Pitch / deg", ["pitch_deg", "imu_pitch_deg"]),
        ("Support margin / m", ["margin_m"]),
    ]
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1000 880" font-family="system-ui" fill="#143347"><rect width="100%" height="100%" fill="#f0f5f7"/>',
        f'<text x="32" y="42" font-size="24" font-weight="bold">Finch 12 · {backend} / double support</text>',
    ]
    for i, (title, keys) in enumerate(panels):
        vals = [r[k] for r in rows for k in keys if r[k] is not None]
        lo, hi = min([0, *vals]), max([0, *vals])
        if i == 0:
            lo = 0.50
        span = max(hi - lo, 0.001)
        svg.append(
            f'<g transform="translate(25 {65 + i * 200})"><rect width="950" height="185" rx="10" fill="white"/><text x="18" y="27" font-weight="bold">{title}</text>'
        )
        for t in range(int(rows[-1]["time_s"] + 1e-8) + 1):
            x = 82 + 842 * t / rows[-1]["time_s"]
            svg.append(
                f'<path d="M{x} 44v112" stroke="#dae4ea"/><text x="{x - 5}" y="175" font-size="12">{t}s</text>'
            )
        for y, v in [(49, hi), (155, lo)]:
            svg.append(f'<text x="12" y="{y}" font-size="13">{v:.3f}</text>')
        for j, k in enumerate(keys):
            color = ["#00766e", "#c64d1c"][j]
            dash = 'stroke-dasharray="6 5"' if j else ""
            pts = " ".join(
                f"{82 + 842 * r['time_s'] / rows[-1]['time_s']:.2f},{155 - 110 * (r[k] - lo) / span:.2f}"
                for r in rows
                if r[k] is not None
            )
            svg.append(
                f'<text x="{610 + j * 155}" y="27" fill="{color}">{k}</text><polyline fill="none" stroke="{color}" {dash} stroke-width="1.7" points="{pts}"/>'
            )
        svg.append("</g>")
    return "".join(svg) + "</svg>"


def trial(backend, out, seconds=6.0, push=0.0, viewer=False):
    if not 5 <= seconds <= 30 or not -35 <= push <= 35:
        raise ValueError(
            "expected 5–30 seconds and horizontal push between -35 and 35 N"
        )
    rows = []
    with Stand(backend) as s:
        context = nullcontext()
        if viewer:
            import mujoco.viewer

            context = mujoco.viewer.launch_passive(s.m, s.d)
        with context as window:
            if window:
                window.cam.type = s.plant.mj.mjtCamera.mjCAMERA_FIXED
                window.cam.fixedcamid = 0
            start = time.monotonic()
            for i in range(round(seconds / DT)):
                if window and not window.is_running():
                    raise RuntimeError("viewer closed before trial completed")
                applied = push if 1600 <= i < 1650 else 0.0
                s.d.xfrc_applied[s.body, 0] = applied
                s.step()
                rows.append(observe(s, applied))
                if window and i % 8 == 0:
                    window.sync()
                    time.sleep(max(0, start + s.d.time - time.monotonic()))
    result = dict(summarize(rows, s.weight), backend=backend, push_N=push)
    if s.manager:
        result["can"] = s.manager.diagnostics()
    out.mkdir(parents=True, exist_ok=True)
    with (out / "stand.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    (out / "summary.json").write_text(
        json.dumps(result, indent=2, allow_nan=False), encoding="utf8"
    )
    (out / "stand.svg").write_text(chart(rows, backend), encoding="utf8")
    return result
