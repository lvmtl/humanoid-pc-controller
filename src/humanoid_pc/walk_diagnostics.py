"""Optional joint and contact telemetry for portable walking and walk-v1."""

import csv
import hashlib
import json
from collections import deque

import numpy as np


def phase(tick, steps):
    """Describe the planned swing at the start of this physics interval."""
    index, offset = divmod(tick - 500, 2250)
    if index < 0:
        return 0, "settle"
    if index >= steps:
        return steps, "hold"
    if offset < 1550:
        stage = "transfer"
    elif offset < 1900:
        stage = "lift"
    else:
        stage = "lower"
    return index + 1, stage


class Diagnostics:
    def __init__(self, walker, directory):
        self.walker = walker
        self.path = directory / "diagnostics.csv"
        robot = walker.robot
        self.names = robot.names
        self.poses = []
        self.parents = robot.model.body_parentid.tolist()
        self.knees = [i for i, name in enumerate(self.names) if "knee" in name.lower()]
        self.initial_yaw = self.yaw()
        self.history = deque(maxlen=5000)
        self.events = {}
        self.first_failure = None
        self.peak_yaw = 0.0
        self.slip = 0.0
        self.clipped = 0
        self.peak_error = 0.0
        self.min_knee = None

    def yaw(self):
        rotation = self.walker.robot.data.xmat[1]
        return np.arctan2(rotation[3], rotation[0])

    def __enter__(self):
        self.stream = self.path.open("x", newline="")
        self.writer = csv.writer(self.stream)
        self.writer.writerow(
            [
                "time_s",
                "step",
                "phase",
                "stance",
                "yaw_rad",
                "lateral_error_m",
                "left_slip_m_s",
                "right_slip_m_s",
                "clipped_fraction",
                "knee_margin_rad",
                "worst_joint",
                "max_error_rad",
                "drive_event",
                *[
                    f"{name}.{field}"
                    for field in ("error_rad", "command_nm", "dispatched_nm")
                    for name in self.names
                ],
            ]
        )
        return self

    def __exit__(self, *args):
        self.stream.close()

    def record(self, tick, row, raw, clipped, dispatched, trip=None):
        walker = self.walker
        robot = walker.robot
        time = row[0]
        if tick % 10 == 0:
            self.poses.append([round(time, 5), robot.data.xpos.round(5).tolist()])
        step, stage = phase(tick, walker.steps)
        loaded = [v >= 0.2 * walker.weight for v in row[7:9]]
        stance = ("none", "left", "right", "both")[loaded[0] + 2 * loaded[1]]
        yaw = self.yaw() - self.initial_yaw
        yaw = float(np.arctan2(np.sin(yaw), np.cos(yaw)))
        self.peak_yaw = max(self.peak_yaw, abs(yaw))
        lateral = float(
            robot.data.subtree_com[1, 1]
            - robot.data.xpos[robot.foot_ids, 1].mean()
            - walker.com[1]
            + walker.feet[:, 1].mean()
            - (walker.feet[1, 1] - walker.com[1]) * walker.shift
        )
        q = robot.position
        error = walker.target - q
        worst = int(np.argmax(np.abs(error)))
        maximum = float(abs(error[worst]))
        self.peak_error = max(self.peak_error, maximum)
        margin = np.minimum(q - robot.bounds[:, 0], robot.bounds[:, 1] - q)
        knee = float(margin[self.knees].min()) if self.knees else None
        if knee is not None:
            self.min_knee = knee if self.min_knee is None else min(knee, self.min_knee)
        count = int(np.count_nonzero(raw != clipped))
        self.clipped += count
        fraction = count / len(self.names)
        self.slip += 0.002 * sum(
            v for v, support in zip(row[12:14], loaded, strict=True) if support
        )
        if not np.isfinite(
            [*raw, *dispatched, *error, yaw, lateral, *row[12:14]]
        ).all():
            raise ValueError("Non-finite walking diagnostics")
        self.writer.writerow(
            [
                time,
                step,
                stage,
                stance,
                yaw,
                lateral,
                *row[12:14],
                fraction,
                knee,
                self.names[worst],
                maximum,
                trip,
                *error,
                *raw,
                *dispatched,
            ]
        )
        sample = {
            "time_s": round(time, 6),
            "step": step,
            "phase": stage,
            "stance": stance,
            "tilt_deg": row[10],
            "yaw_rad": yaw,
            "lateral_error_m": lateral,
            "worst_joint": self.names[worst],
            "max_error_rad": maximum,
            "clipped_fraction": fraction,
            "knee_margin_rad": knee,
        }
        self.history.append(sample)
        if count and "clipping" not in self.events:
            self.events["clipping"] = dict(
                sample, joint=self.names[int(np.argmax(np.abs(raw - clipped)))]
            )
        if knee is not None and knee <= 0 and "knee_limit" not in self.events:
            self.events["knee_limit"] = dict(
                sample, joint=self.names[self.knees[int(np.argmin(margin[self.knees]))]]
            )
        if stance == "none" and tick >= 500 and "support_loss" not in self.events:
            self.events["support_loss"] = sample
        if trip:
            self.events["drive_trip"] = dict(sample, reason=trip)
        if row[10] >= 5 or row[11]:
            self.events.setdefault("upright_failure", sample)

    def finish(self, report):
        self.stream.flush()
        history = list(self.history)
        last = history[-1]
        failure = report["first_failure_s"]
        first = None
        if failure is not None:
            first = min(history, key=lambda item: abs(item["time_s"] - failure))
            if abs(first["time_s"] - failure) > 0.001:
                first = self.events["upright_failure"]
            before = [t for t, _, _ in report["steps"] if t < failure]
            start = before[-2] if len(before) >= 2 else 0.0
            window = {"start_s": start, "end_s": failure}
        else:
            window = None
        poses = self.path.with_name("poses.json")
        with poses.open("x") as stream:
            json.dump(
                {"parents": self.parents, "frames": self.poses},
                stream,
                separators=(",", ":"),
            )
        return {
            "poses_sha256": hashlib.sha256(poses.read_bytes()).hexdigest(),
            "trace": self.path.name,
            "sha256": hashlib.sha256(self.path.read_bytes()).hexdigest(),
            "peak_abs_yaw_rad": self.peak_yaw,
            "foot_slip_m": self.slip,
            "saturation_fraction": self.clipped
            / (len(self.names) * round(last["time_s"] / 0.002)),
            "max_error_rad": self.peak_error,
            "min_knee_margin_rad": self.min_knee,
            "events": self.events,
            "first_failure": first,
            "preceding_steps": window,
            "final_window_s": [max(0.0, round(last["time_s"] - 5, 6)), last["time_s"]],
        }
