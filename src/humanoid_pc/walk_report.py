"""Independent checks from measured, world-frame samples."""

import csv
import json
import time
from contextlib import nullcontext
from pathlib import Path

import numpy as np

from .gait_report import observe
from .standing import DT, SIDES
from .walk import Walk


def measure_steps(rows, weight):
    def col(key):
        return np.array([r[key] for r in rows])

    forces = np.column_stack([col(k + "_N") for k in SIDES])
    feet = [np.column_stack([col(k + "_x_m"), col(k + "_y_m")]) for k in SIDES]
    events = []
    for j, k in enumerate(SIDES):
        air = (
            (col(k + "_clear_m") > 0.01)
            & (forces[:, j] < 1)
            & (forces[:, 1 - j] > 0.9 * weight)
        )
        edges = np.flatnonzero(np.diff(np.r_[False, air, False].astype(int)))
        for a, b in edges.reshape(-1, 2):
            if b - a < 50:
                continue
            stance = feet[1 - j][a:b]
            touch = np.flatnonzero(forces[b:, j] > 5)
            if not len(touch):
                continue
            events.append(
                {
                    "foot": k,
                    "start_s": float(a * DT),
                    "contact_s": float((b + touch[0] + 1) * DT),
                    "air_s": float((b - a) * DT),
                    "advance_m": float(feet[j][b - 1, 0] - feet[j][a, 0]),
                    "stance_drift_m": float(
                        np.max(np.linalg.norm(stance - stance[0], axis=1))
                    ),
                    "zmp_margin_m": float(
                        col(SIDES[1 - j] + "_zmp_margin_m")[a:b].min()
                    ),
                }
            )
    events.sort(key=lambda e: e["start_s"])
    return forces, feet, events


def evaluate(rows, plan, weight):
    def col(key):
        return np.array([r[key] for r in rows])

    forces, feet, events = measure_steps(rows, weight)
    x = col("base_x_m")
    last = slice(-1000, None)
    distance = float(x[last].mean() - 0.034)
    speed = float(col("speed_m_s")[last].max())
    residual = float(np.ptp(x[last]))
    zmp = float(
        np.sqrt(
            np.mean(
                sum(
                    (col("zmp_" + a + "_m") - col("ref_" + a + "_m")) ** 2 for a in "xy"
                )
            )
        )
    )
    checks = {
        "distance": abs(distance - plan.distance) < 0.005,
        "steps": len(events) == plan.count,
        "alternation": all(
            e["foot"] == SIDES[i % 2]
            and (not i or events[i - 1]["contact_s"] < e["start_s"])
            for i, e in enumerate(events)
        ),
        "forward": all(e["advance_m"] > 0.02 and e["air_s"] > 0.3 for e in events),
        "support": all(
            e["stance_drift_m"] < 0.005 and e["zmp_margin_m"] > 0.003 for e in events
        ),
        "balance": not col("other_contact").any()
        and col("tilt_deg").max() < 5
        and zmp < 0.035,
        "stop": speed < 0.02
        and residual < 0.003
        and col("tilt_deg")[last].max() < 1
        and np.all(col("phase")[last] == "stand"),
        "double_support": forces[last].min() > 0.25 * weight
        and abs(forces[last].sum(axis=1).mean() / weight - 1) < 0.02,
        "feet_at_goal": all(
            abs(f[last, 0].mean() - 0.044 - plan.distance) < 0.025 for f in feet
        ),
    }
    return {
        "passed": all(checks.values()),
        "checks": {k: bool(v) for k, v in checks.items()},
        "measured_steps": len(events),
        "distance_m": distance,
        "max_tilt_deg": float(col("tilt_deg").max()),
        "zmp_rmse_m": zmp,
        "last_2s_max_speed_m_s": speed,
        "last_2s_drift_m": residual,
        "final_load_N": forces[last].mean(axis=0).tolist(),
        "events": events,
    }


def run_walk(out, backend="mujoco", viewer=False, **options):
    return run_trial(Walk(backend, **options), out, viewer, options, evaluate, "walk")


def run_trial(session, out, viewer, options, evaluator, mode):
    rows = []
    with session as s:
        ctx = nullcontext()
        if viewer:
            import mujoco.viewer

            ctx = mujoco.viewer.launch_passive(s.m, s.d)
        with ctx as window:
            if window:
                window.cam.azimuth = 115
                window.cam.elevation = -12
                window.cam.distance = 2.15
            start = time.monotonic()
            while s.clock < round(s.duration / DT):
                if window and not window.is_running():
                    raise RuntimeError("viewer closed early")
                s.step()
                row = observe(s)
                row.update(
                    phase=s.phase,
                    step=s.index,
                    base_y_m=float(s.d.qpos[1]),
                    ref_x_m=s.ref[0],
                    ref_y_m=s.ref[1],
                    preview_x_m=s.preview_com[0],
                    preview_y_m=s.preview_com[1],
                )
                if mode == "omni":
                    for name, body in zip(
                        ("base", *SIDES), (s.body, *s.feet), strict=True
                    ):
                        matrix = s.d.xmat[body]
                        row[name + "_yaw_rad"] = float(np.arctan2(matrix[3], matrix[0]))
                rows.append(row)
                if window and len(rows) % 8 == 0:
                    window.cam.lookat[:] = [*s.d.qpos[:2], 0.64]
                    window.sync()
                    time.sleep(max(0, start + s.d.time - time.monotonic()))
    report = dict(
        evaluator(rows, s.plan, s.weight),
        backend=s.backend,
        duration_s=len(rows) * DT,
        settings=options,
    )
    if s.manager:
        report["can"] = s.manager.diagnostics()
    out = Path(out)
    out.mkdir(exist_ok=True, parents=True)
    with (out / "walk.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    (out / "summary.json").write_text(
        json.dumps(report, indent=2, allow_nan=False), encoding="utf8"
    )
    # Thin only the replay. CSV and acceptance checks retain every physics step.
    keys = [
        "time_s",
        "left_N",
        "right_N",
        "base_x_m",
        "left_clear_m",
        "right_clear_m",
        "left_x_m",
        "right_x_m",
        "left_y_m",
        "right_y_m",
        "com_x_m",
        "com_y_m",
        "zmp_x_m",
        "zmp_y_m",
        "ref_y_m",
        "tilt_deg",
        "phase",
    ]
    if mode == "omni":
        keys.extend(["base_y_m", "base_yaw_rad", "left_yaw_rad", "right_yaw_rad"])
    samples = []
    for row in rows[9::10]:
        d = {k: round(row[k], 7) if k != "phase" else row[k] for k in keys}
        d["goal_y_m"] = d.pop("ref_y_m")
        samples.append(d)
    payload = json.dumps(
        {"rows": samples, "report": dict(report, mode=mode)},
        allow_nan=False,
        separators=(",", ":"),
    ).replace("<", "\\u003c")
    template = Path(__file__).with_name("assets") / "gait.html"
    (out / "index.html").write_text(
        template.read_text(encoding="utf8").replace("__PAYLOAD__", payload),
        encoding="utf8",
    )
    return report
