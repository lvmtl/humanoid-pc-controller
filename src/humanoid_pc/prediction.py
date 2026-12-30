"""Simulation-only feedback prediction for a known torque queue."""

from collections import deque
from copy import copy

import mujoco as mj
import numpy as np

from . import portable_walk as walk


class PredictiveWalker(walk.Walker):
    """Roll forward a copy of the current state using only queued commands."""

    def __init__(self, robot, seed, kp, kd, delay):
        super().__init__(robot, seed, kp, kd)
        self.pending = deque(
            (np.zeros_like(robot.limits) for _ in range(delay)), maxlen=delay
        )
        self.preview = copy(robot)
        self.use_applied_force = True
        self.preview.manager = None
        self.preview.data = mj.MjData(robot.model)

    def command(self, tick, step_scale=1.0):
        live = self.robot
        predicted = self.preview.data
        mj.mj_copyData(predicted, live.model, live.data)
        if not self.use_applied_force:
            predicted.xfrc_applied[:] = 0
        for torque in self.pending:
            predicted.ctrl[:] = torque
            mj.mj_step(live.model, predicted)
        mj.mj_forward(live.model, predicted)
        self.robot = self.preview
        try:
            command = super().command(tick, step_scale)
        finally:
            self.robot = live
        self.pending.append(np.clip(command, -live.limits, live.limits))
        return command
