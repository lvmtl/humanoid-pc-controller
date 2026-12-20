"""Online, contact-gated footsteps on a persistent floating plant."""

from math import atan2

import numpy as np

from .gait import Gait, smooth
from .omni import ankle, integrate, leg_targets, rotation
from .standing import DT

PERIOD = 2.4
LIMIT = np.array([0.07, 0.014, 0.09]) / PERIOD
ZERO = (0.0, 0.0, 0.0)


class Live(Gait):
    def __init__(self, backend="mujoco", *, xml=None):
        super().__init__("step", backend, xml=xml)
        self.twist = np.zeros(3)
        self.deadline = -1.0
        self.latched = False
        self.phase = "stand"
        self.elapsed = 0.0
        self.steps = 0
        self.left = 0.5
        self.poses = np.zeros((2, 3))
        self.anchor = np.zeros(3)
        self.heights = np.zeros(2)
        self.airborne = False

    def balance_axes(self):
        return rotation(self.imu.yaw)

    def send(self, twist=ZERO, *, stop=False, reset=False):
        """Refresh a 250 ms lease. Only an explicit neutral reset clears the latch."""
        v = np.asarray(twist, dtype=float)
        if (
            v.shape != (3,)
            or not np.isfinite(v).all()
            or np.any(abs(v) > LIMIT + 1e-10)
        ):
            self.send(stop=True)
            raise ValueError("invalid velocity")
        if stop:
            self.latched = True
        elif reset and not v.any() and self.phase == "stand":
            self.latched = False
        self.twist[:] = 0 if self.latched else v
        self.deadline = self.d.time + 0.25

    def measured(self, j):
        body = self.feet[j]
        m = self.d.xmat[body]
        yaw = atan2(m[3], m[0])
        yaw += 2 * np.pi * round((self.poses[j, 2] - yaw) / (2 * np.pi))
        xy = self.d.xpos[body, :2] - ankle((0.0, 0.0, yaw), j)
        return np.r_[xy, yaw]

    def transition(self, phase):
        self.phase = phase
        self.elapsed = 0.0
        self.start_load = self.left
        self.start_feet = self.poses.copy()
        self.start_lift = self.heights.copy()
        if phase in ("transfer", "settle"):
            self.observed = np.array([self.measured(k) for k in range(2)])

    def control(self):
        if self.d.time > self.deadline and self.twist.any():
            self.send(stop=True)
        j = self.steps % 2
        if self.phase == "stand" and self.twist.any():
            self.transition("transfer")
        if self.latched:
            if self.phase == "transfer":
                self.transition("settle")
            elif self.phase == "swing":
                self.transition("lower")
        self.elapsed += DT
        t = self.elapsed
        if self.phase in ("transfer", "settle"):
            settling = self.phase == "settle"
            u = smooth(t / 1.5)
            self.left = self.start_load + u * (
                (0.5 if settling else j) - self.start_load
            )
            self.poses = self.start_feet + u * (self.observed - self.start_feet)
            if t >= 1.5:
                if settling:
                    self.transition("stand")
                elif (
                    not self.twist.any()
                    and np.linalg.norm(self.poses[j] - self.anchor) < 0.004
                ):
                    self.transition("settle")
                else:
                    self.target = integrate(self.anchor, self.twist, PERIOD)
                    self.transition("swing")
        elif self.phase in ("swing", "lower"):
            if self.phase == "swing":
                v = t / 0.9
                self.poses[j] = self.start_feet[j] + smooth((v - 0.08) / 0.84) * (
                    self.target - self.start_feet[j]
                )
                self.heights[j] = 0.045 * (smooth(2 * v) - smooth(2 * v - 1))
            else:
                self.heights[j] = self.start_lift[j] * (1 - smooth(t / 0.45))
                v = t / 0.45
            force = self.contacts()[0]
            if self.clearance()[j] > 0.01 and force[j] < 1:
                self.airborne = True
            if v >= 1 and force[j] > 2 and (self.airborne or self.phase == "lower"):
                self.anchor = self.measured(j)
                self.steps += 1
                self.airborne = False
                closing = np.linalg.norm(self.poses[j] - self.poses[1 - j]) < 0.005
                self.transition(
                    "settle"
                    if self.latched or (not self.twist.any() and closing)
                    else "transfer"
                )
            elif t > 1.45:
                raise RuntimeError("missing touchdown")
        points = [
            ankle(f, k) + 0.046 * rotation(f[2])[:, 0] for k, f in enumerate(self.poses)
        ]
        ref = self.left * points[0] + (1 - self.left) * points[1]
        q = leg_targets(self.poses, self.heights, self.left, ref)
        return self.track(q, self.left, ref)
