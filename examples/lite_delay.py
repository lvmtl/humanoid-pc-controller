"""Evaluate a simulation-only predictor under the two walk-v1 torque delays."""

import argparse
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from copy import copy
from itertools import product
from pathlib import Path

import mujoco as mj
import numpy as np
from lite_gains import GAINS, short_trial

from humanoid_pc import portable_walk as walk
from humanoid_pc import walk_suite as suite
from humanoid_pc.sweep import environment, prepare


class PredictiveWalker(walk.Walker):
    """Roll forward a copy of the current state using only queued commands."""

    def __init__(self, robot, seed, kp, kd, delay):
        super().__init__(robot, seed, kp, kd)
        self.pending = deque(
            (np.zeros_like(robot.limits) for _ in range(delay)), maxlen=delay
        )
        self.preview = copy(robot)
        self.preview.manager = None
        self.preview.data = mj.MjData(robot.model)

    def command(self, tick, step_scale=1.0):
        live = self.robot
        predicted = self.preview.data
        mj.mj_copyData(predicted, live.model, live.data)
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


def trial(task):
    out, group, backend, case = task
    source, profile = walk.load_profile("berkeley-lite")
    profile["kp"], profile["kd"] = GAINS[group]
    folder = out / group / backend / case
    result = short_trial(
        source, profile, backend, case, folder, False, predictor=PredictiveWalker
    )
    print(group, backend, case, result["status"], result["duration_s"], flush=True)
    return dict(result, group=group)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=2)
    args = parser.parse_args()
    out = prepare(args.out)
    tasks = list(product([out], ["A", "D"], suite.BACKENDS, ["delay-2ms", "delay-6ms"]))
    data = {
        "environment": environment(),
        "protocol": "predictive-delay-v1",
        "asset_sha256": suite.signature("berkeley-lite"),
        "trials": [],
    }
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        for row in pool.map(trial, tasks):
            data["trials"].append(row)
            suite.write_json(out / "matrix.json", data)


if __name__ == "__main__":
    main()
