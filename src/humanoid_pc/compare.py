"""Lockstep comparison of direct and CAN-mediated joint control."""

import json
from pathlib import Path

import numpy as np

from .demo import march
from .robot import Robot


def compare(seconds, out):
    if not 0.002 <= seconds <= 30:
        raise ValueError("comparison duration must be 0.002–30 seconds")
    with Robot() as direct, Robot(backend="virtual_can") as virtual:
        names = direct.names
        steps = round(seconds * direct.frequency)
        data = np.empty((steps, len(names), 4))
        for i in range(steps):
            goals = march((i + 1) * direct.dt)
            a = direct.step(goals)
            b = virtual.step(goals)
            data[i] = [
                [goals[n], a.position[n], b.position[n], b.torque[n]] for n in names
            ]
    diff = data[:, :, 2] - data[:, :, 1]
    summary = {
        "steps": steps,
        "frequency_hz": direct.frequency,
        "max_abs_delta_rad": float(np.max(np.abs(diff))),
        "rms_delta_rad": float(np.sqrt(np.mean(diff**2))),
        "rms_tracking_rad": {
            k: float(np.sqrt(np.mean((data[:, :, j] - data[:, :, 0]) ** 2)))
            for j, k in [(1, "mujoco"), (2, "virtual_can")]
        },
        "per_joint_max_rad": dict(
            zip(names, np.max(np.abs(diff), axis=0).tolist(), strict=True)
        ),
        "can": virtual.manager.diagnostics(),
    }
    out.mkdir(exist_ok=True, parents=True)
    (out / "summary.json").write_text(
        json.dumps(summary, indent=2, allow_nan=False), encoding="utf8"
    )
    payload = json.dumps(
        {"names": names, "samples": data.round(7).tolist(), "stats": summary},
        separators=(",", ":"),
        allow_nan=False,
    ).replace("<", "\\u003c")
    template = Path(__file__).with_name("assets") / "compare.html"
    (out / "index.html").write_text(
        template.read_text(encoding="utf8").replace("__DATA__", payload),
        encoding="utf8",
    )
    return summary
