"""Estimate fixed torque latency from actuator observations in simulation."""

from collections import deque

import numpy as np

from .prediction import PredictiveWalker


class DelayEstimator:
    """Compare the last applied torque to a bounded history of commands."""

    def __init__(self):
        self.history = deque(maxlen=4)
        self.error = np.zeros(4)
        self.delay = 0
        self.samples = 0

    def observe(self, applied):
        if len(self.history) < self.history.maxlen:
            return
        residual = np.asarray(self.history)[::-1] - applied
        self.error += np.sum(residual**2, axis=1)
        self.samples += 1
        self.delay = int(np.argmin(self.error))

    def record(self, command):
        self.history.append(command.copy())


class AdaptiveWalker(PredictiveWalker):
    """Use measured actuator torques, without access to the disturbance schedule."""

    def __init__(self, robot, seed, kp, kd):
        super().__init__(robot, seed, kp, kd, 0)
        self.use_applied_force = False
        self.estimator = DelayEstimator()
        self.previous_velocity = robot.data.qvel[1]
        self.offset = 0.0
        self.peak_offset = 0.0
        self.changes = []

    def command(self, tick, step_scale=1.0):
        live = self.robot
        velocity = live.data.qvel[1]
        self.offset = np.clip(
            0.99 * self.offset - 0.25 * (velocity - self.previous_velocity),
            -0.02,
            0.02,
        )
        self.peak_offset = max(self.peak_offset, abs(self.offset))
        self.previous_velocity = velocity
        estimate = self.estimator
        estimate.observe(live.data.ctrl)
        self.update_preview(tick)
        raw = super().command(tick, step_scale)
        estimate.record(np.clip(raw, -live.limits, live.limits))
        return raw

    def update_preview(self, tick):
        estimate = self.estimator
        if estimate.delay != self.pending.maxlen:
            self.changes.append([tick, estimate.delay])
            self.pending = deque(
                list(estimate.history)[-estimate.delay :] if estimate.delay else [],
                maxlen=estimate.delay,
            )

    def solve(self, t, advance, lateral, lift):
        # Keep the swing closer to the ground while correcting lateral roll.
        roll_offset = 0.15 * self.robot.data.xmat[1, 5]
        return super().solve(
            t, advance, lateral + self.offset + roll_offset, lift * 0.55
        )
