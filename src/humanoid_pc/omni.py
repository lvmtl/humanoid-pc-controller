"""Body-frame twist commands and world-frame footholds for Finch 18."""

from math import atan2, cos, hypot, sin

import numpy as np

from .gait import HEIGHT, smooth
from .kinematics import leg_ik
from .walk import Walk, preview


def rotation(yaw):
    c, s = cos(yaw), sin(yaw)
    return np.array([[c, -s], [s, c]])


def integrate(pose, twist, seconds):
    """Exact SE(2) exponential, including the zero angular rate limit."""
    turn = twist[2] * seconds
    travel = seconds * np.sinc(turn / (2 * np.pi))
    delta = rotation(pose[2] + turn / 2) @ twist[:2] * travel
    return np.array([*(pose[:2] + delta), pose[2] + turn])


def ankle(pose, side):
    return np.asarray(pose[:2]) + rotation(pose[2])[:, 1] * (
        0.076 if side == 0 else -0.076
    )


class OmniPlan:
    """Sample velocity segments on a two-second alternating landing grid."""

    period = 2.0

    def __init__(self, commands):
        poses = [np.zeros(3)]
        self.commands = []
        self.targets = []
        hold = 0
        for vx, vy, wz, seconds in commands:
            if hold:
                raise ValueError("zero velocity ends the sequence")
            if not (
                abs(vx) <= 0.035
                and abs(vy) <= 0.007
                and abs(wz) <= 0.045
                and 2 <= seconds <= 60
                and seconds % 2 == 0
            ):
                raise ValueError(
                    "max |vx|=0.035, |vy|=0.007 m/s, |wz|=0.045 rad/s; duration must be even (2–60 s)"
                )
            if len(poses) - 1 + seconds / 2 > 30:
                raise ValueError("total command time exceeds 60 s")
            self.commands.append([vx, vy, wz, seconds])
            if vx == vy == wz == 0:
                hold = seconds
                continue
            for _ in range(int(seconds / 2)):
                mid = integrate(poses[-1], (vx, vy, wz), 1)
                poses.append(integrate(mid, (vx, vy, wz), 1))
                self.targets.append(mid)
        if not self.commands:
            raise ValueError("empty command sequence")
        self.offsets = np.zeros((2, 3))
        self.previous_offsets = self.offsets.copy()
        self.goal = poses[-1]
        if self.targets:
            self.targets.extend([self.goal, self.goal])
        self.count = len(self.targets)
        self.end = 0.6 + self.count * self.period
        self.duration = self.end + 4 + hold
        self.stances = [np.zeros((2, 3))]
        for i, pose in enumerate(self.targets):
            feet = self.stances[-1].copy()
            feet[i % 2] = pose
            self.stances.append(feet)
        ts = np.arange(0, self.duration + 0.03, 0.01)
        self.ref = np.array([self.sample(t)[-1] for t in ts])
        self.com = preview(self.ref)

    def sample(self, t):
        u = max(0.0, (t - 0.6) / self.period)
        i = min(int(u), self.count)
        j = i % 2
        feet = self.stances[i].copy()
        heights = np.zeros(2)
        if not self.count:
            left, phase = 0.5, "stand"
        elif i == self.count:
            left = (1 - j) + (j - 0.5) * smooth((t - self.end) / 1.5)
            phase = "stop" if t < self.end + 1.5 else "stand"
        else:
            p = u - i
            start = 1 - j if i else 0.5
            left = start + (j - start) * smooth(p / 0.55)
            v = (p - 0.55) / 0.45
            feet[j] += smooth((v - 0.08) / 0.84) * (self.targets[i] - feet[j])
            heights[j] = 0.045 * (smooth(2 * v) - smooth(2 * v - 1))
            phase = "ready" if t < 0.6 else "move" if i < self.count - 2 else "brake"
        points = [
            ankle(f, k) + 0.046 * rotation(f[2])[:, 0] for k, f in enumerate(feet)
        ]
        ref = left * points[0] + (1 - left) * points[1]
        return phase, i, feet, heights, left, ref

    def command(self, t, correction=0.0):
        phase, i, feet, lift, left, ref = self.sample(t)
        k = min(int(t * 100), len(self.com) - 2)
        xy = self.com[k] + min(1.0, t * 100 - k) * (self.com[k + 1] - self.com[k])
        # Blend measured stance error during load transfer, then remove
        # the swing foot error as it converges to its next world target.
        p = (t - 0.6) / self.period - i
        offsets = self.previous_offsets + smooth(p / 0.5) * (
            self.offsets - self.previous_offsets
        )
        if i < self.count:
            offsets[i % 2] *= 1 - smooth(((p - 0.55) / 0.45 - 0.08) / 0.84)
        feet += offsets
        return phase, i, leg_targets(feet, lift, left, xy), left, ref, xy


def leg_targets(feet, lift, left, xy):
    """Resolve world-frame ankle poses about the yawing pelvis."""
    yaw = feet[:, 2].mean()
    axes = rotation(yaw)
    pelvis = xy + axes @ [-0.012, 0.018 * (2 * left - 1)]
    q = []
    for j, foot in enumerate(feet):
        hip = pelvis + axes[:, 1] * (0.076 if j == 0 else -0.076)
        x, y = rotation(foot[2]).T @ (ankle(foot, j) - hip)
        h = HEIGHT - lift[j]
        roll = atan2(y, h)
        q.extend(
            [0.0, -0.12, 0.0, foot[2] - yaw, roll, *leg_ik(x, -hypot(h, y)), -roll]
        )
    return np.array(q)


class OmniWalk(Walk):
    def __init__(self, commands, backend="mujoco"):
        super().__init__(backend, plan=OmniPlan(commands))

    def balance_axes(self):
        return rotation(self.imu.yaw)

    def on_landing(self):
        # Use simulated foot odometry once per landing. Keep the reference
        # ZMP and planned waypoints fixed in the world frame.
        plan = self.plan
        plan.previous_offsets = plan.offsets.copy()
        plan.previous_offsets[(self.index - 1) % 2] = 0.0
        for j, body in enumerate(self.feet):
            mat = self.d.xmat[body]
            yaw = atan2(mat[3], mat[0])
            origin = self.d.xpos[body, :2] - ankle((0.0, 0.0, yaw), j)
            plan.offsets[j] = np.r_[origin, yaw] - plan.stances[self.index][j]
