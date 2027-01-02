"""Optional direct MuJoCo kernel with the reference NumPy linear solver."""

import hashlib
import sys
from pathlib import Path

import mujoco as mj
import numpy as np


def simulate(walker, rows, stream, progress):
    try:
        from . import _fast
    except ImportError as exc:
        raise ValueError("Native walking is unavailable in this build") from exc
    if any(
        getattr(mj, name)() is not None
        for name in dir(mj)
        if name.startswith("get_mjcb_")
    ):
        raise ValueError("Native walking does not support global MuJoCo callbacks")

    robot = walker.robot
    n = robot.model.nu
    if not (
        np.array_equal(robot.qids, np.arange(7, n + 7))
        and np.array_equal(robot.vids, np.arange(6, n + 6))
    ):
        raise ValueError("Native walking requires contiguous joint order")
    library = (
        f"libmujoco.{mj.__version__}.dylib"
        if sys.platform == "darwin"
        else f"libmujoco.so.{mj.__version__}"
    )
    torque = np.empty((len(rows), n))
    reg = walker.regularizer

    # Use the same LAPACK gufunc as numpy.linalg.solve for float64 vectors.
    try:
        from numpy.linalg._umath_linalg import solve1 as solve_vector
    except ImportError:
        solve_vector = None
    gram = np.empty_like(reg)
    solution = np.empty(15)
    delta = np.empty(robot.model.nv)
    matmul = np.matmul

    def solve(a, e):
        if e.dot(e) ** 0.5 < 1e-5:
            return None
        matmul(a, a.T, out=gram)
        np.add(gram, reg, out=gram)
        if solve_vector is None:
            solution[:] = np.linalg.solve(gram, e)
        else:
            solve_vector(gram, e, out=solution)
        return matmul(a.T, solution, out=delta)

    def flush(start, end):
        batch = rows[start:end]
        batch[:, 10] = np.degrees(np.arccos(batch[:, 10]))
        if not np.isfinite(batch).all():
            raise ValueError("Non-finite measurement")
        stream.write(_fast.csv_block(batch))
        progress["samples"] = end
        return bool(batch[-1, 10] > 15)

    with np.errstate(invalid="raise", over="raise"):
        _fast.run(
            str(Path(mj.__file__).parent / library), walker, rows, torque, solve, flush
        )
    return hashlib.sha256(
        torque[: progress["samples"]].astype("<f8", copy=False)
    ).hexdigest()
