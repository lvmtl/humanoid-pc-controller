"""The walk-v1 experiment. Every case starts in a fresh MuJoCo session."""

import csv
import hashlib
import json
import time
from collections import deque
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from . import portable_walk as walk
from .topology import MODELS, TopologyRobot
from .virtual_can import FeedbackRangeError

DT = 0.002
TICKS = 12500
PUSH_START = 2300
PUSH_TICKS = 50
BACKENDS = ("mujoco", "virtual_can")
ROBOTS = ("op3", "berkeley-lite")


@dataclass(frozen=True)
class Case:
    step_scale: float = 1.0
    push_bw: float = 0.0
    delay_ticks: int = 0

    def force(self, tick, weight):
        if PUSH_START <= tick < PUSH_START + PUSH_TICKS:
            return self.push_bw * weight
        return 0.0


CASES = {
    "nominal": Case(),
    "short": Case(step_scale=0.75),
    "long": Case(step_scale=1.25),
    "push-left": Case(push_bw=0.025),
    "push-right": Case(push_bw=-0.025),
    "delay-2ms": Case(delay_ticks=1),
    "delay-6ms": Case(delay_ticks=3),
}

PROTOCOL = {
    "name": "walk-v1",
    "acceptance": "portable-walk-v1",
    "multiccd": False,
    "stop_tilt_deg": 15.0,
    "load_threshold_bw": 0.2,
    "dt_s": DT,
    "ticks": TICKS,
    "push_start_tick": PUSH_START,
    "push_ticks": PUSH_TICKS,
    "push_axis": "world_y",
    "delay_fill": "zero_torque",
    "cases": {name: asdict(case) for name, case in CASES.items()},
}

FIELDS = walk.TRACE_FIELDS + [
    "left_slip_m_s",
    "right_slip_m_s",
    "left_y_m",
    "right_y_m",
    "push_y_n",
    "command_norm_nm",
    "dispatched_norm_nm",
    "tracking_mse_rad2",
    "clipped_joints",
    "limit_margin_rad",
]


class TorqueDelay:
    """FIFO after clipping and before gearing and frame quantization."""

    def __init__(self, ticks, joints):
        self.queue = deque(np.zeros(joints) for _ in range(ticks))

    def dispatch(self, torque):
        self.queue.append(torque.copy())
        return self.queue.popleft()


def signature(name):
    """Fingerprint a packaged description and its local geometry dependencies."""
    source = MODELS[name]
    digest = hashlib.sha256()
    for path in sorted(source.parent.rglob("*")):
        if path.suffix.lower() in {".stl", ".urdf", ".xml", ".obj", ".png"}:
            digest.update(path.relative_to(source.parent).as_posix().encode() + b"\0")
            digest.update(hashlib.sha256(path.read_bytes()).digest())
    return digest.hexdigest()


def write_json(path, data):
    path.write_text(
        json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )


def measure(walker, case, rows, *, recorder=None, prefill=False):
    robot = walker.robot
    delay = TorqueDelay(case.delay_ticks, len(robot.names))
    if robot.model.opt.timestep != DT:
        raise ValueError("walk-v1 requires a 2 ms physics interval")
    for tick in range(TICKS):
        force = case.force(tick, walker.weight)
        robot.data.xfrc_applied[1, 1] = force
        raw = walker.command(tick, case.step_scale)
        clipped = np.clip(raw, -robot.limits, robot.limits)
        if prefill and tick == 0:
            delay.queue = deque(clipped.copy() for _ in range(case.delay_ticks))
        dispatched = delay.dispatch(clipped)
        trip = None
        try:
            walker.apply(dispatched)
        except FeedbackRangeError as error:
            # The physics step is complete. Retain this observation and end the trial.
            trip = str(error)
        q = robot.position
        margin = np.minimum(q - robot.bounds[:, 0], robot.bounds[:, 1] - q)
        row = [
            *walk.observe(walker, include_slip=True),
            *robot.data.xpos[robot.foot_ids, 1],
            force,
            np.linalg.norm(clipped),
            np.linalg.norm(dispatched),
            np.mean(np.square(walker.target - q)),
            np.count_nonzero(clipped != raw),
            margin.min(),
        ]
        if not np.isfinite(row).all():
            raise RuntimeError("non-finite observation")
        rows.append(row)
        if recorder is not None:
            recorder.record(tick, row, raw, clipped, dispatched, trip)
        if trip:
            return trip
        if row[10] > PROTOCOL["stop_tilt_deg"]:
            return "Tilt exceeded 15 deg."
    return None


def summarize(rows, height, weight, count, case, stop_reason=None):
    """Keep the portable walk's acceptance checks and add robustness metrics."""
    verdict = walk.evaluate(
        np.asarray(rows)[:, : len(walk.TRACE_FIELDS)], weight, height
    )
    if stop_reason:
        verdict["checks"]["no_trip"] = False
        verdict["passed"] = False
    data = dict(zip(FIELDS, np.asarray(rows).T, strict=True))
    drift = slip = 0.0
    for side in ("left", "right"):
        loaded = data[f"{side}_N"] >= PROTOCOL["load_threshold_bw"] * weight
        motion = np.hypot(np.diff(data[f"{side}_x_m"]), np.diff(data[f"{side}_y_m"]))
        slip += DT * data[f"{side}_slip_m_s"][loaded].sum()
        drift += motion[loaded[1:] & loaded[:-1]].sum()
    planned = 0.084 * height * case.step_scale
    status = "PASS" if verdict["passed"] else "FAIL"
    bad = (data["tilt_deg"] >= 5) | (data["other_contact"] > 0)
    if len(rows) == TICKS and not stop_reason:
        bad[-500:] |= (
            (data["speed_m_s"][-500:] >= 0.02)
            | (data["left_N"][-500:] <= 0.2 * weight)
            | (data["right_N"][-500:] <= 0.2 * weight)
        )
    else:
        status = "STOPPED"
    first, violation = None, None
    if not verdict["passed"]:
        # Step sequence and net travel can only be judged when the trial ends.
        index = np.flatnonzero(bad)[0] if bad.any() else -1
        first = round(float(data["time_s"][index]), 6)
        if data["tilt_deg"][index] >= 5:
            violation = "tilt"
        elif data["other_contact"][index]:
            violation = "non_foot_contact"
        elif stop_reason:
            violation = "drive_trip"
        elif bad.any():
            violation = "final_support_or_speed"
        else:
            violation = "step_sequence_or_travel"
    push = {}
    if case.push_bw:
        push = {
            "force_n": case.push_bw * weight,
            "applied_ticks": int(np.count_nonzero(data["push_y_n"])),
            "pre_push_load_bw": (
                [float(data[k][PUSH_START - 1] / weight) for k in ("left_N", "right_N")]
                if len(rows) > PUSH_START
                else None
            ),
        }
    return {
        **verdict,
        "status": status,
        "stop_reason": stop_reason,
        "step_count": len(verdict["steps"]),
        "duration_s": len(rows) * DT,
        "first_failure_s": first,
        "first_violation": violation,
        "planned_m": float(planned),
        "travel_in_heights": float(verdict["distance_m"] / height),
        "travel_ratio": float(verdict["distance_m"] / planned),
        "tracking_rmse_rad": float(np.sqrt(data["tracking_mse_rad2"].mean())),
        "support_drift_m": float(drift),
        "foot_slip_m": float(slip),
        "saturation_fraction": float(
            data["clipped_joints"].sum() / (len(rows) * count)
        ),
        "min_margin_rad": float(data["limit_margin_rad"].min()),
        "push": push,
    }


def trial(model, backend, name, out, kp_scale=1.0, dynamic_lite=False):
    """Save retained measurements even if this case tips over or faults."""
    case = CASES[name]
    directory = Path(out) / model / backend / name
    directory.mkdir(parents=True, exist_ok=False)
    rows = []
    result = {
        "model": model,
        "backend": backend,
        "case": name,
        "settings": asdict(case),
        "asset_sha256": signature(model),
        "trace": f"{model}/{backend}/{name}/trace.csv",
    }
    start = time.perf_counter()
    try:
        use_dynamic = dynamic_lite and model == "berkeley-lite"
        source, profile = walk.load_profile(
            walk.PROFILES / "berkeley-lite-sweep.yaml" if use_dynamic else model
        )
        result["profile"] = profile
        with TopologyRobot(
            source,
            feet=profile["feet"],
            backend=backend,
            torque_limit=profile.get("torque_limit", 5.0),
        ) as robot:
            controller = walk.Walker
            if use_dynamic:
                from .dynamic import DynamicWalker

                controller = DynamicWalker
                result["controller"] = "dynamic"
            walker = controller(
                robot,
                profile["seed"],
                profile.get("kp", 8.0) * kp_scale,
                profile.get("kd", 0.35),
            )
            walker.crouch = profile.get("crouch", 0.009)
            result.update(
                height_m=float(walker.height),
                weight_n=float(walker.weight),
                joint_count=len(robot.names),
                kp=walker.kp,
                kd=walker.kd,
                crouch=walker.crouch,
            )
            stop_reason = measure(walker, case, rows)
            result.update(
                summarize(
                    rows,
                    walker.height,
                    walker.weight,
                    len(robot.names),
                    case,
                    stop_reason,
                )
            )
    except (
        RuntimeError,
        ValueError,
        KeyError,
        FloatingPointError,
        np.linalg.LinAlgError,
    ) as exc:
        result.update(
            status="ERROR", passed=False, error=str(exc), first_failure_s=len(rows) * DT
        )
    result.update(samples=len(rows), elapsed_s=time.perf_counter() - start)
    with (directory / "trace.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(FIELDS)
        writer.writerows(rows)
    write_json(directory / "summary.json", result)
    return result
