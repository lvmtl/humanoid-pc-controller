"""Alternating support and finite-preview LIPM tracking for Finch 18."""

from math import atan2, ceil, hypot

import numpy as np

from .gait import HEIGHT, Gait, smooth
from .kinematics import leg_ik
from .standing import DT


def preview(ref, dt=0.01, horizon=200):
    """Jerk-input LIPM, infinite-horizon state cost with finite ZMP preview."""
    A = np.array([[1, dt, dt**2 / 2], [0, 1, dt], [0, 0, 1.0]])
    b = np.array([dt**3 / 6, dt**2 / 2, dt])
    c = np.array([1.0, 0.0, -0.67 / 9.81])
    Q = np.outer(c, c)
    P = Q.copy()
    for _ in range(2000):
        denom = 1e-5 + b @ P @ b
        k = b @ P @ A / denom
        F = A - np.outer(b, k)
        new = Q + A.T @ P @ F
        if np.max(abs(new - P)) < 1e-10:
            break
        P = new
    else:
        raise RuntimeError("Riccati iteration failed")
    g = b / denom
    weights = []
    for _ in range(horizon):
        weights.append(g @ c)
        g = F @ g
    padded = np.pad(ref, ((0, horizon), (0, 0)), mode="edge")
    state = np.zeros((3, 2))
    state[0] = ref[0]
    path = []
    for i, r in enumerate(ref):
        path.append(state[0].copy())
        jerk = -k @ state + k[0] * r + weights @ (padded[i + 1 : i + 1 + horizon] - r)
        state = A @ state + np.outer(b, jerk)
    return np.array(path)


class Plan:
    def __init__(self, distance=1.0, length=0.10, cadence=24.0, lift=0.045):
        if not (
            0.3 <= distance <= 2
            and 0.07 <= length <= 0.11
            and 18 <= cadence <= 30
            and 0.035 <= lift <= 0.055
        ):
            raise ValueError(
                "distance 0.3–2 m, length 0.07–0.11 m, cadence 18–30 steps/min, lift 0.035–0.055 m"
            )
        self.distance, self.lift = distance, lift
        n = ceil(distance / length)
        increments = np.ones(n + 1)
        increments[[0, -1]] = 0.5
        self.landings = np.r_[0.0, 0.0, np.cumsum(increments) * distance / n, distance]
        self.count = n + 2
        self.period = 60 / cadence
        self.end = 0.6 + self.period * self.count
        self.duration = self.end + 4.0
        self.ts = np.arange(0, self.duration + 0.03, 0.01)
        self.ref = np.array([self.sample(t)[-1] for t in self.ts])
        self.com = preview(self.ref)

    def sample(self, t):
        u = max(0.0, (t - 0.6) / self.period)
        i = min(int(u), self.count)
        feet = np.zeros(2)
        heights = np.zeros(2)
        j = i % 2
        feet[j], feet[1 - j] = self.landings[i : i + 2]
        if i == self.count:
            left = 1 - j + (0.5 - (1 - j)) * smooth((t - self.end) / 1.5)
            phase = "stop" if t < self.end + 1.5 else "stand"
        else:
            p = u - i
            left = (0.5 if not i else 1 - j) * (1 - smooth(p / 0.55)) + j * smooth(
                p / 0.55
            )
            v = (p - 0.55) / 0.45
            feet[j] += smooth((v - 0.08) / 0.84) * (self.landings[i + 2] - feet[j])
            heights[j] = self.lift * (smooth(2 * v) - smooth(2 * v - 1))
            phase = "start" if i < 2 else "brake" if i >= self.count - 2 else "cruise"
            if t < 0.6:
                phase = "ready"
        ref = np.array(
            [0.046 + left * feet[0] + (1 - left) * feet[1], 0.076 * (2 * left - 1)]
        )
        return phase, i, feet, heights, left, ref

    def command(self, t, correction=0.0):
        phase, i, feet, lift, left, ref = self.sample(t)
        k = min(int(t * 100), len(self.com) - 2)
        xy = self.com[k] + min(1.0, t * 100 - k) * (self.com[k + 1] - self.com[k])
        x, y = xy[0] - 0.012 + correction, xy[1] * 1.24
        angles = []
        for foot, z in zip(feet, lift, strict=True):
            h = HEIGHT - z
            roll = atan2(-y, h)
            angles.extend(
                [0.0, -0.12, 0.0, 0.0, roll, *leg_ik(foot - x, -hypot(h, y)), -roll]
            )
        return phase, i, np.array(angles), left, ref, xy


class Walk(Gait):
    def __init__(
        self, backend="mujoco", *, plan=None, xml=None, scale=1.0, effort=1.0, **kwargs
    ):
        self.plan = plan or Plan(**kwargs)
        super().__init__("step", backend, xml=xml, scale=scale, effort=effort)
        self.duration = self.plan.duration
        self.phase = "ready"
        self.index = 0
        self.correction = 0.0
        self.landed = 0
        self.air = False
        self.clock = 0
        self.wait = 0

    def on_landing(self):
        """Hook for adjusting the next swing from the measured stance."""

    def control(self):
        t = self.clock * DT
        _phase, i, _feet, _, _, _ = self.plan.sample(t)
        force = self.contacts()[0]
        if i > self.index:
            if self.landed < i:
                self.wait += 1
                if self.wait > 250:
                    raise RuntimeError("missing touchdown")
                t -= DT
            else:
                self.index = i
                self.on_landing()
                self.wait = 0
        # Trim residual fore-aft tracking error only after the closing step.
        if self.index == self.plan.count and isinstance(self.plan, Plan):
            error = self.plan.distance + 0.034 - self.d.qpos[0] / self.scale
            self.correction = float(
                np.clip(self.correction + DT * 3 * error, -0.025, 0.025)
            )
        if not self.wait:
            self.clock += 1
        if self.index < self.plan.count:
            j = self.index % 2
            if (
                self.clearance()[j] > 0.01 * self.scale
                and force[j] < 1
                and force[1 - j] > 0.9 * self.weight
            ):
                self.air = True
            if self.air and force[j] > 2:
                self.landed = self.index + 1
                self.air = False
        self.phase, _, q, left, self.ref, self.preview_com = self.plan.command(
            t, self.correction
        )
        self.ref = self.ref * self.scale
        self.preview_com = self.preview_com * self.scale
        return self.track(q, left, self.ref)
