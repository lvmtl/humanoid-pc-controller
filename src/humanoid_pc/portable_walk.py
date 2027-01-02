"""Slow, alternating walking with a shared numerical IK and support controller."""

import csv
import hashlib
import json
import platform
from contextlib import ExitStack, contextmanager
from functools import lru_cache
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml

from .gait import smooth
from .robot import UniqueLoader
from .topology import MODELS, TopologyRobot, leg_chain

PROFILES = Path(__file__).with_name("assets") / "walking"
BUILTIN_PROFILES = (*MODELS, "berkeley-lite-endurance")


@lru_cache(maxsize=32)
def _completed_strides(height, step_scale, steps):
    # Accumulate in the same order as the original loop to preserve rounding.
    advance = [0.0, 0.0]
    offsets = [tuple(advance)]
    for k in range(steps):
        advance[k % 2] += (
            0.028 * height * step_scale * (1 if k in (0, steps - 1) else 2)
        )
        offsets.append(tuple(advance))
    return offsets


def schedule(t, height, step_scale=1.0, steps=4):
    """Transfer load before each swing and close the stance on the final step."""
    shift = 0.0
    # The preceding transfer can overlap the active step for up to 3.1 s.
    active = max(0, min(steps, int((t - 1) // 4.5)))
    start = max(0, active - 1)
    advance = np.array(
        _completed_strides(height, step_scale, steps)[start], dtype=float
    )
    lift = np.zeros(2)
    for k in range(start, min(steps, active + 1)):
        a = t - 1 - k * 4.5
        side = k % 2
        shift += (-1) ** side * (smooth(a / 3.1) - smooth((a - 4.5) / 3.1))
        lift[side] += (
            0.035 * height * (smooth((a - 3.1) / 0.7) - smooth((a - 3.8) / 0.7))
        )
        advance[side] += (
            0.028
            * height
            * step_scale
            * (1 if k in (0, steps - 1) else 2)
            * smooth((a - 3.2) / 1.2)
        )
    return shift, advance, lift


class Walker:
    def __init__(self, robot, seed, kp=8.0, kd=0.35):
        self.kp, self.kd = kp, kd
        self.steps = 4
        self.heading_gain = 0.0
        self.crouch = 0.009
        self.robot = robot
        m, d = robot.model, robot.data
        # Convex pairs can produce a different contact manifold across MuJoCo
        # versions. Keep collision detection on with single-point convex CCD.
        if hasattr(mj.mjtDisableBit, "mjDSBL_MULTICCD"):
            m.opt.disableflags |= int(mj.mjtDisableBit.mjDSBL_MULTICCD)
        elif hasattr(mj.mjtEnableBit, "mjENBL_MULTICCD"):
            m.opt.enableflags &= ~int(mj.mjtEnableBit.mjENBL_MULTICCD)
        mj.mj_forward(m, d)
        self.height = d.qpos[2]
        self.feet = d.xpos[robot.foot_ids].copy()
        self.orientation = d.xquat[robot.foot_ids].copy()
        self.initial_orientation = self.orientation.copy()
        self.com = d.subtree_com[1].copy()
        self.weight = m.body_mass.sum() * 9.81
        self.ik = mj.MjData(m)
        self.ik.qpos[:] = d.qpos
        self.jacobian = np.zeros((15, m.nv))
        self.jacobian[14, 2] = 1
        self.com_jacobian = np.empty((3, m.nv))
        self.regularizer = 1e-4 * np.eye(15)
        self.errors = np.empty(15)
        # Discover leg chains by ancestry, independent of joint names and order.
        active = set(range(3))
        for foot in robot.foot_ids:
            active.update(m.joint(name).dofadr[0] for name in leg_chain(m, foot))
        self.locked = sorted(set(range(m.nv)) - active)
        for name, value in seed.items():
            if name not in robot.names:
                raise ValueError(f"Unknown joint seed: {name}")
            joint = m.joint(name)
            lo, hi = robot.bounds[robot.names.index(name)]
            if (
                joint.dofadr[0] not in active
                or type(value) not in (float, int)
                or not lo <= value <= hi
            ):
                raise ValueError("expected a finite leg joint seed within joint limits")
            self.ik.qpos[joint.qposadr[0]] = value

    def solve(self, t, advance, lateral, lift):
        r = self.robot
        m, d = r.model, self.ik
        A, errors = self.jacobian, self.errors
        targets = self.feet.copy()
        targets[:, 0] += advance
        targets[:, 2] += lift
        center = self.com[:2] + [advance.mean(), lateral]
        height = self.height * (1 - self.crouch * smooth(t))
        for _ in range(12):
            # IK needs only body transforms, subtree COM and motion axes.
            mj.mj_kinematics(m, d)
            mj.mj_comPos(m, d)
            for j, foot in enumerate(r.foot_ids):
                start = 6 * j
                mj.mj_jacBody(
                    m, d, A[start : start + 3], A[start + 3 : start + 6], foot
                )
                errors[start : start + 3] = targets[j] - d.xpos[foot]
                mj.mju_subQuat(
                    errors[start + 3 : start + 6], self.orientation[j], d.xquat[foot]
                )
            mj.mj_jacSubtreeCom(m, d, self.com_jacobian, 1)
            A[12:14] = self.com_jacobian[:2]
            errors[12:14] = center - d.subtree_com[1, :2]
            errors[14] = height - d.qpos[2]
            if np.linalg.norm(errors) < 1e-5:
                break
            A[:, self.locked] = 0
            update = A.T @ np.linalg.solve(A @ A.T + self.regularizer, errors)
            mj.mj_integratePos(m, d.qpos, update, 1)
            d.qpos[r.qids] = np.clip(d.qpos[r.qids], *r.bounds.T)
        return d.qpos[r.qids].copy()

    def command(self, tick, step_scale=1.0):
        """Compute the unclipped joint command from current feedback."""
        r = self.robot
        m, d = r.model, r.data
        t = tick * 0.002
        shift, advance, lift = schedule(t, self.height, step_scale, self.steps)
        lateral = (self.feet[1, 1] - self.com[1]) * shift
        self.shift = shift
        if tick % 5 == 0:
            if self.heading_gain:
                # Counter yaw drift with bounded world-frame foot targets.
                yaw = np.arctan2(d.xmat[1, 3], d.xmat[1, 0])
                angle = np.clip(-self.heading_gain * yaw, -0.2, 0.2)
                rotation = np.array([np.cos(angle / 2), 0.0, 0.0, np.sin(angle / 2)])
                for side in range(2):
                    mj.mju_mulQuat(
                        self.orientation[side], rotation, self.initial_orientation[side]
                    )
            self.error = (
                d.subtree_com[1, 1]
                - d.xpos[r.foot_ids, 1].mean()
                - self.com[1]
                + self.feet[:, 1].mean()
                - lateral
            )
            correction = np.clip(
                0.65 * self.error, -0.035 * self.height, 0.035 * self.height
            )
            self.target = self.solve(t, advance, lateral - correction, lift)
        force = d.qfrc_bias - d.qfrc_passive
        jac = np.zeros((3, m.nv))
        x = (
            d.subtree_com[1, 0]
            + 0.05 * d.qvel[0]
            + 0.18 * d.xmat[1, 2]
            + 0.05 * d.qvel[4]
        )
        y = np.clip(
            1.5 * self.error + 0.3 * d.qvel[1],
            -0.023 * self.height,
            0.023 * self.height,
        )
        for foot, share in zip(
            r.foot_ids, ((1 - shift) / 2, (1 + shift) / 2), strict=True
        ):
            mj.mj_jac(m, d, jac, None, np.array([x, d.xpos[foot, 1] + y, 0]), foot)
            force -= jac[2] * self.weight * share
        position, velocity = r.position, d.qvel[r.vids]
        if r.manager and r.manager.ticks:
            position = r.home + r.manager.q / r.ratio
            velocity = r.manager.dq / r.ratio
        return force[r.vids] + r.limits * (
            self.kp * (self.target - position) - self.kd * velocity
        )

    def apply(self, torque):
        """Dispatch a bounded joint-space torque through the selected backend."""
        r = self.robot
        if r.manager:
            r.manager.advance(torque / r.ratio)
        else:
            r.advance(torque)

    def step(self, tick):
        limits = self.robot.limits
        raw = self.command(tick)
        clipped = np.clip(raw, -limits, limits)
        self.apply(clipped)
        return raw, clipped


TRACE_FIELDS = [
    "time_s",
    "base_x_m",
    "base_y_m",
    "left_x_m",
    "right_x_m",
    "left_z_m",
    "right_z_m",
    "left_N",
    "right_N",
    "speed_m_s",
    "tilt_deg",
    "other_contact",
]


@contextmanager
def walking_session(
    source,
    config,
    backend,
    *,
    controller="baseline",
    delay_ticks=0,
    steps=4,
    kp_scale=1.0,
):
    """Own the robot and controller for a single walking experiment."""
    feet = config["feet"]
    if len(feet) != 2 or feet[0] == feet[1]:
        raise ValueError("expected two different feet")
    with TopologyRobot(
        source, backend=backend, feet=feet, torque_limit=config.get("torque_limit", 5.0)
    ) as robot:
        yield create_walker(
            robot,
            config,
            controller=controller,
            delay_ticks=delay_ticks,
            steps=steps,
            kp_scale=kp_scale,
        )


def create_walker(
    robot, config, *, controller="baseline", delay_ticks=0, steps=4, kp_scale=1.0
):
    """Build a controller for an open robot session using one profile contract."""
    validate_steps(steps)
    if type(delay_ticks) is not int or delay_ticks < 0:
        raise ValueError("Expected a nonnegative integer delay")
    if not np.isfinite(kp_scale) or kp_scale <= 0:
        raise ValueError("Expected a finite positive gain scale")
    gains = (config["seed"], config.get("kp", 8.0) * kp_scale, config.get("kd", 0.35))
    if controller == "baseline":
        walker = Walker(robot, *gains)
    elif controller == "predictive":
        from .prediction import PredictiveWalker

        walker = PredictiveWalker(robot, *gains, delay_ticks)
    elif controller == "adaptive":
        from .adaptive import AdaptiveWalker

        walker = AdaptiveWalker(robot, *gains)
    elif controller == "dynamic":
        from .dynamic import DynamicWalker

        walker = DynamicWalker(robot, *gains)
    else:
        raise ValueError(f"Unknown walking controller: {controller}")
    walker.crouch = config.get("crouch", 0.009)
    walker.steps = steps
    return walker


def observe(walker, *, include_slip=False):
    r = walker.robot
    m, d = r.model, r.data
    loads = np.zeros(2)
    if include_slip:
        slip = np.zeros(2)
        jac = np.empty((3, m.nv))
    other = False
    for i, contact in enumerate(d.contact):
        if r.floor not in contact.geom:
            continue
        geom = contact.geom[1] if contact.geom[0] == r.floor else contact.geom[0]
        body = m.geom_bodyid[geom]
        if body not in r.foot_ids:
            other = True
        else:
            wrench = np.zeros(6)
            mj.mj_contactForce(m, d, i, wrench)
            side = r.foot_ids.index(body)
            loads[side] += wrench[0]
            if include_slip:
                # World XY is tangent to the stationary horizontal floor.
                mj.mj_jac(m, d, jac, None, contact.pos, body)
                slip[side] += wrench[0] * np.linalg.norm(jac[:2] @ d.qvel)
    row = [
        d.time,
        *d.qpos[:2],
        *d.xpos[r.foot_ids, 0],
        *d.xpos[r.foot_ids, 2],
        *loads,
        np.linalg.norm(d.qvel[:3]),
        np.degrees(np.arccos(np.clip(d.xmat[1, 8], -1, 1))),
        int(other),
    ]
    if include_slip:
        row.extend(slip / np.maximum(loads, 1e-12))
    return row


def validate_steps(steps):
    if type(steps) is not int or steps % 2 or not 2 <= steps <= 100:
        raise ValueError("steps must be an even integer from 2 to 100")


def stop_for_tilt(tilt_deg):
    return tilt_deg > 15


def evaluate(rows, weight, height, steps=4):
    validate_steps(steps)
    data = np.asarray(rows, dtype=float)
    if (
        data.ndim != 2
        or data.shape[1] != len(TRACE_FIELDS)
        or not len(data)
        or len(data) > 3500 + 2250 * steps
        or np.any(data[:, 7:11] < 0)
        or np.any(data[:, 10] > 180)
        or np.any(data[:-1, 10] > 15)
        or not np.isin(data[:, 11], [0, 1]).all()
        or not np.isfinite(data).all()
        or not np.isfinite([weight, height]).all()
        or min(weight, height) <= 0
        or not np.allclose(
            data[:, 0], np.arange(1, len(data) + 1) * 0.002, rtol=0, atol=1e-7
        )
    ):
        raise ValueError("Invalid or discontinuous walking trace")
    events = []
    for j in range(2):
        airborne = (data[:, 7 + j] < 1) & (data[:, 8 - j] > 0.8 * weight)
        edges = np.flatnonzero(np.diff(np.r_[False, airborne, False].astype(int)))
        for a, b in edges.reshape(-1, 2):
            if (
                b - a < 100
                or b >= len(data)
                or data[b : min(b + 1000, len(data)), 7 + j].max() < 0.2 * weight
            ):
                continue
            travel = data[b, 3 + j] - data[a, 3 + j]
            lift = data[a:b, 5 + j].max() - data[a, 5 + j]
            if travel > 0.005 * height and lift > 0.01 * height:
                events.append((float(data[a, 0]), j, float(travel)))
    events.sort()
    last = data[-500:]
    distance = float(last[:, 1].mean() - data[0, 1])
    first_violation = np.flatnonzero((data[:, 10] >= 5) | (data[:, 11] != 0))
    checks = {
        "alternating_steps": [e[1] for e in events] == [0, 1] * (steps // 2),
        "complete": len(data) == 3500 + 2250 * steps,
        "forward": bool(distance > 0.04 * height * (steps - 1) / 3),
        "upright": bool(data[:, 10].max() < 5 and not data[:, 11].any()),
        "stopped": len(last) == 500
        and bool(last[:, 9].max() < 0.02 and last[:, 7:9].min() > 0.2 * weight),
    }
    upright_failure = (
        float(data[first_violation[0], 0]) if len(first_violation) else None
    )
    if checks["complete"]:
        bad_hold = (last[:, 9] >= 0.02) | (last[:, 7:9].min(axis=1) <= 0.2 * weight)
        if bad_hold.any():
            first_violation = np.append(
                first_violation, len(data) - 500 + bad_hold.argmax()
            )
    passed = all(checks.values())
    return {
        "passed": passed,
        "first_failure_s": None
        if passed
        else float(data[first_violation.min() if len(first_violation) else -1, 0]),
        "stop_reason": "tilt" if stop_for_tilt(data[-1, 10]) else None,
        "first_upright_failure_s": upright_failure,
        "checks": checks,
        "steps": events,
        "distance_m": distance,
        "peak_tilt_deg": float(data[:, 10].max()),
        "final_speed_m_s": float(last[:, 9].max()),
    }


def load_profile(profile):
    """Read one walking profile with model paths relative to its YAML file."""
    path = (
        PROFILES / (str(profile) + ".yaml")
        if str(profile) in BUILTIN_PROFILES
        else Path(profile)
    )
    config = yaml.load(path.read_text(), Loader=UniqueLoader)
    required = {"model", "feet", "seed"}
    allowed = required | {"kp", "kd", "torque_limit", "crouch"}
    if not isinstance(config, dict) or not config:
        raise ValueError("Expected a YAML mapping with model, feet and seed")
    if missing := required - config.keys():
        raise ValueError(f"Missing profile fields: {sorted(missing)}")
    if extra := config.keys() - allowed:
        raise ValueError(f"Unknown profile fields: {sorted(map(str, extra))}")
    if (
        not isinstance(config["model"], str)
        or not config["model"].strip()
        or not isinstance(config["feet"], list)
        or not all(isinstance(n, str) and n.strip() for n in config["feet"])
        or not isinstance(config["seed"], dict)
        or not all(isinstance(name, str) for name in config["seed"])
    ):
        raise ValueError("invalid walking profile: check model, feet and joint seeds")
    for field in ("kp", "kd", "torque_limit", "crouch"):
        if field in config and (
            type(config[field]) not in (float, int)
            or not np.isfinite(float(config[field]))
            or config[field] <= 0
        ):
            raise ValueError(f"{field}: expected finite positive gain or torque limit")
    source = config["model"]
    if source not in MODELS:
        source = path.parent / source
    if config.get("crouch", 0.009) > 0.06:
        raise ValueError("crouch must be at most 0.06")
    return source, config


def run(
    profile, backend, out, *, steps=4, heading_gain=0.0, diagnostics=False, fast=False
):
    source, config = load_profile(profile)
    return run_config(
        source,
        config,
        backend,
        out,
        steps=steps,
        heading_gain=heading_gain,
        diagnostics=diagnostics,
        fast=fast,
    )


def run_config(
    source,
    config,
    backend,
    out,
    *,
    steps=4,
    heading_gain=0.0,
    diagnostics=False,
    fast=False,
):
    """Run a validated configuration, including one prepared in memory."""
    validate_steps(steps)
    if type(heading_gain) not in (float, int) or not 0 <= heading_gain <= 1:
        raise ValueError("heading gain must be between 0 and 1")
    if fast and (backend != "mujoco" or diagnostics or heading_gain):
        raise ValueError(
            "Fast mode requires direct MuJoCo without diagnostics or heading feedback"
        )
    progress = {"samples": 0}
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        raise FileExistsError(f"Choose an empty output directory: {out}")
    with (out / "trace.csv").open("x", newline="") as stream:
        try:
            report = _simulate(
                stream,
                progress,
                source,
                config,
                backend,
                steps,
                heading_gain,
                diagnostics,
                fast,
            )
        except (Exception, KeyboardInterrupt) as error:
            status = (
                "INVALID"
                if not progress["samples"]
                and isinstance(error, (ValueError, KeyError, FileNotFoundError))
                else "ERROR"
            )
            if isinstance(error, KeyboardInterrupt):
                status = "INTERRUPTED"
            _save(
                out,
                {
                    "status": status,
                    "passed": False,
                    "backend": backend,
                    "requested_steps": steps,
                    "samples": progress["samples"],
                    "error": type(error).__name__,
                    "message": str(error),
                },
            )
            raise
    _save(out, report)
    return report


def _save(out, report):
    pending = out / "summary.tmp"
    pending.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    pending.replace(out / "summary.json")


def _simulate(
    stream, progress, source, config, backend, steps, heading_gain, diagnostics, fast
):
    with ExitStack() as stack:
        walker = stack.enter_context(
            walking_session(source, config, backend, steps=steps)
        )
        robot = walker.robot
        walker.heading_gain = heading_gain
        if diagnostics:
            from .walk_diagnostics import Diagnostics

            recorder = stack.enter_context(
                Diagnostics(walker, Path(stream.name).parent)
            )
        writer = csv.writer(stream)
        writer.writerow(TRACE_FIELDS)
        measurements = np.empty((3500 + 2250 * steps, len(TRACE_FIELDS)))
        if fast:
            from .fast import simulate

            digest = simulate(walker, measurements, stream, progress)
            rows = measurements[: progress["samples"]]
        else:
            for tick in range(len(measurements)):
                raw, clipped = walker.step(tick)
                row = observe(walker, include_slip=diagnostics)
                if not np.isfinite(row).all():
                    raise ValueError(f"Non-finite measurement at tick {tick}")
                if diagnostics:
                    recorder.record(tick, row, raw, clipped, clipped)
                    row = row[: len(TRACE_FIELDS)]
                writer.writerow(row)
                measurements[tick] = row
                progress["samples"] = tick + 1
                if stop_for_tilt(row[10]):
                    break
            rows = measurements[: tick + 1]
        report = evaluate(rows, walker.weight, walker.height, steps)
        if fast:
            report.update(kernel="cpp", torque_sha256=digest)
        if diagnostics:
            report["diagnostics"] = recorder.finish(report)
        report.update(
            robot.metadata(),
            status="PASS"
            if report["passed"]
            else "STOPPED"
            if report["stop_reason"]
            else "FAIL",
            torque_limit=config.get("torque_limit", 5.0),
            crouch=walker.crouch,
            contact={
                "solver": int(robot.model.opt.solver),
                "cone": int(robot.model.opt.cone),
                "iterations": robot.model.opt.iterations,
                "disableflags": robot.model.opt.disableflags,
                "enableflags": robot.model.opt.enableflags,
                "floor_friction": robot.model.geom_friction[robot.floor].tolist(),
            },
            backend=backend,
            profile=config,
            requested_steps=steps,
            heading_gain=heading_gain,
            simulated_s=len(rows) * 0.002,
            final_lateral_m=float(rows[-1][2] - rows[0][2]),
            peak_lateral_m=float(max(abs(row[2] - rows[0][2]) for row in rows)),
            samples=len(rows),
            mujoco=mj.__version__,
            multiccd=False,
            python=platform.python_version(),
            platform=platform.platform(),
            numpy=np.__version__,
            timestep_s=robot.model.opt.timestep,
            initial_height_m=walker.height,
            weight_N=walker.weight,
            kp=walker.kp,
            kd=walker.kd,
            mesh_sha256={
                str(path.relative_to(robot.path.parent)): hashlib.sha256(
                    path.read_bytes()
                ).hexdigest()
                for path in sorted(robot.path.parent.rglob("*"))
                if path.suffix.lower() in {".stl", ".obj", ".dae", ".ply"}
            },
        )
    return report
