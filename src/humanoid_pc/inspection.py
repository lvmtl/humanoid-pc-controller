"""Diagnose model and profile compatibility with the simulation fixtures."""

import difflib
import hashlib
import os
import platform
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml

from . import portable_walk, topology_report
from .bench.damiao import Profile
from .topology import (
    MODELS,
    ModelIssue,
    TopologyRobot,
    leg_chain,
    sole_bottom,
    transmission_ratios,
)


def _diagnostic(error):
    """Keep actionable compiler details without publishing local directories."""
    if isinstance(error, ModelIssue):
        return error.code, str(error), error.fix
    if isinstance(error, ET.ParseError):
        return "XML", str(error), "Correct the XML at the indicated line and column."
    if isinstance(error, OSError):
        filename = Path(error.filename).name if error.filename else "input"
        return (
            "FILE",
            f"{filename}: {error.strerror}",
            "Check the path and file permissions.",
        )
    detail = re.sub(r"(?:[A-Za-z]:)?[/\\](?:[^\s'\"/\\]+[/\\])+", "", str(error))
    if any(
        word in detail.lower()
        for word in (
            "open file",
            "opening file",
            "asset",
            "mesh",
            "include",
            "no such file",
        )
    ):
        return (
            "ASSET",
            detail,
            "Restore the referenced file and check meshdir, includes and filename case.",
        )
    return (
        "COMPILE",
        detail,
        "Check the named element, its limits and inertial values in the model.",
    )


def _candidate_feet(robot):
    """Propose only a unique pair near the lowest primitive, ordered by world Y."""
    m, d = robot.model, robot.data
    heights = {}
    for i in range(1, m.nbody):
        if not m.body(i).name or not leg_chain(m, i):
            continue
        try:
            heights[i] = sole_bottom(m, d, i)
        except ModelIssue as error:
            if error.code != "SOLE_SHAPE":
                continue
            # Include unsupported low colliders in the search. Otherwise an
            # ankle capsule can be skipped in favor of an upper leg cylinder.
            for geom in np.flatnonzero(m.geom_bodyid == i):
                if not ((m.geom_contype[geom] | m.geom_conaffinity[geom]) & 1):
                    continue
                if m.geom_type[geom] != mj.mjtGeom.mjGEOM_CAPSULE:
                    continue
                radius, half_length = m.geom_size[geom, :2]
                bottom = (
                    d.geom_xpos[geom, 2]
                    - radius
                    - half_length * abs(d.geom_xmat[geom, 8])
                )
                heights[i] = min(heights.get(i, np.inf), bottom)
    if not heights:
        return []
    cutoff = min(heights.values()) + 0.005
    ids = sorted(
        (i for i, z in heights.items() if z <= cutoff), key=lambda i: -d.xpos[i, 1]
    )
    return [m.body(i).name for i in ids]


def _seed(robot, chains):
    """Suggest a small knee bend only where the joint limits favor one sign."""
    seeds = {}
    for chain in chains.values():
        knees = [name for name in chain if "knee" in name.lower()]
        if len(knees) != 1:
            continue
        name = knees[0]
        lo, hi = robot.bounds[robot.names.index(name)]
        allowed = [x for x in (0.25, -0.25) if lo < x < hi]
        if len(allowed) == 1:
            seeds[name] = allowed[0]
    return seeds


class Inspection:
    def __init__(self, backend, support, walk):
        self.report = {
            "schema": "inspection-v1",
            "backend": backend,
            "requested": {"support": support, "walk": walk},
            "environment": {
                "python": platform.python_version(),
                "mujoco": mj.__version__,
                "numpy": np.__version__,
                "system": platform.system(),
            },
            "checks": [],
            "passed": True,
        }

    def record(self, status, code, message, fix=""):
        self.report["checks"].append(
            {"status": status, "code": code, "message": message, "fix": fix}
        )
        if status in ("FAIL", "BLOCKED"):
            self.report["passed"] = False

    def fail(self, error):
        self.record("FAIL", *_diagnostic(error))

    def drives(self, robot):
        drive = Profile.load()
        ratios = transmission_ratios(robot.limits)
        joints = {}
        self.report["joints"] = joints
        overflow = False
        for i, name in enumerate(robot.names):
            interval = (robot.bounds[i] - robot.home[i]) * ratios[i]
            joints[name] = {
                "range_rad": robot.bounds[i].tolist(),
                "range_source": "model"
                if robot.model.joint(name).limited[0]
                else "fixture",
                "home_rad": float(robot.home[i]),
                "effort_nm": float(robot.limits[i]),
                "effort_source": "urdf" if name in robot.effort_sources else "fixture",
                "ratio": float(ratios[i]),
                "encoder_rad": interval.tolist(),
                "encoder_limit_rad": drive.p_max,
            }
            if not name.isidentifier():
                self.record(
                    "FAIL" if self.report["backend"] == "virtual_can" else "WARN",
                    "CAN_NAME",
                    f"{name}: virtual drives require identifier-style joint names.",
                    "Use direct MuJoCo or replace punctuation and spaces with underscores in the model and profile.",
                )
                overflow = True
            if max(abs(interval)) > drive.p_max:
                overflow = True
                self.record(
                    "FAIL" if self.report["backend"] == "virtual_can" else "WARN",
                    "ENCODER_RANGE",
                    f"{name}: home {robot.home[i]:.3f} rad, ratio {ratios[i]:g}, needs "
                    f"[{interval[0]:.3f}, {interval[1]:.3f}] rad, {drive.model} allows ±{drive.p_max:g} rad.",
                    "Use direct MuJoCo or review effort limits and transmission. Do not clip joint travel.",
                )
        if not overflow:
            self.record(
                "PASS",
                "ENCODER_RANGE",
                f"All joint ranges fit the virtual {drive.model} encoder.",
            )
        return not overflow

    def feet(self, robot, config):
        m, d = robot.model, robot.data
        candidates = _candidate_feet(robot)
        self.report["foot_candidates"] = candidates
        feet = config.get("feet")
        if feet is None:
            if len(candidates) != 2:
                # Foot-like names help localize missing colliders, never decide the mapping.
                for i in range(1, m.nbody):
                    body = m.body(i).name
                    if re.search(r"(?:^|_)(?:foot|sole)(?:_|$)", body.lower()):
                        try:
                            sole_bottom(m, d, i)
                        except ModelIssue as error:
                            self.record("WARN", error.code, str(error), error.fix)
                self.record(
                    "BLOCKED",
                    "FEET_AMBIGUOUS",
                    f"Expected two low sole candidates, found {candidates}.",
                    "Supply --feet LEFT RIGHT using two collision-bearing body names.",
                )
                return
            feet = config["feet"] = candidates
            self.record(
                "WARN",
                "FEET_INFERRED",
                f"Proposed left and right feet {feet} using world +Y as left.",
                "Confirm with --feet LEFT RIGHT after checking orientation.",
            )
        if len(feet) != 2 or feet[0] == feet[1]:
            self.record(
                "FAIL",
                "FEET_PAIR",
                f"Invalid foot bodies {feet}.",
                "Provide two distinct names in left, right order.",
            )
            return
        available = [m.body(i).name for i in range(1, m.nbody) if m.body(i).name]
        chains, bottoms = {}, {}
        self.report["leg_chains"] = chains
        for name in feet:
            if name not in available:
                match = difflib.get_close_matches(name, candidates or available, n=1)
                hint = (
                    f"Did you mean {match[0]}?"
                    if match
                    else f"Check body names. Candidates include {candidates}."
                )
                self.record(
                    "FAIL", "FOOT_UNKNOWN", f"Unknown foot body '{name}'.", hint
                )
                continue
            body = m.body(name).id
            chains[name] = leg_chain(m, body)
            if not chains[name]:
                self.record(
                    "FAIL",
                    "LEG_EMPTY",
                    f"{name} has no actuated ancestors.",
                    "Select a moving foot body.",
                )
            try:
                bottoms[name] = sole_bottom(m, d, body)
            except ModelIssue as error:
                self.fail(error)
        if len(bottoms) != 2 or not all(chains.values()):
            return
        left, right = feet
        if d.body(left).xpos[1] <= d.body(right).xpos[1]:
            self.record(
                "FAIL",
                "FOOT_ORDER",
                f"Expected {left} to lie left of {right} in world Y.",
                "Check left/right order and align the robot with +X forward, +Y left and +Z up.",
            )
            return
        if abs(bottoms[left] - bottoms[right]) > 0.005:
            self.record(
                "WARN",
                "SOLE_HEIGHT",
                "Sole heights differ by more than 5 mm.",
                "Check the neutral pose, foot offsets and collision shapes.",
            )
        self.record("PASS", "FEET", f"Active sole colliders on {left} and {right}.")
        self.seeds(robot, config, chains)
        self.ik(robot, feet)
        return True

    def seeds(self, robot, config, chains):
        if "seed" not in config:
            config["seed"] = _seed(robot, chains)
            self.record(
                "WARN",
                "SEED_REVIEW",
                f"Suggested knee seeds in radians {config['seed']}.",
                "Check knee axes and add missing bends before walking.",
            )
        for name, value in config["seed"].items():
            if not any(name in chain for chain in chains.values()):
                self.record(
                    "FAIL",
                    "SEED_JOINT",
                    f"{name} is outside both leg chains.",
                    "Choose a joint listed in leg_chains.",
                )
                continue
            lo, hi = robot.bounds[robot.names.index(name)]
            if (
                type(value) not in (int, float)
                or not np.isfinite(float(value))
                or not lo <= value <= hi
            ):
                self.record(
                    "FAIL",
                    "SEED_RANGE",
                    f"{name}: seed {value} outside [{lo:g}, {hi:g}] rad.",
                    "Use a finite knee bend within the joint limits.",
                )

    def ik(self, robot, feet):
        for name in feet:
            goal = robot.data.body(name).xpos + [0.002, 0, 0]
            _, residual = robot.solve_position(name, goal)
            if residual > 0.001:
                self.record(
                    "WARN",
                    "IK",
                    f"{name}: {residual * 1000:.2f} mm residual for a 2 mm forward target.",
                    "Review joint axes, reach and the neutral pose.",
                )
            else:
                self.record(
                    "PASS",
                    "IK",
                    f"{name}: {residual * 1000:.3f} mm residual for a 2 mm forward target.",
                )

    def initial_contacts(self, robot):
        """Report the deepest penetration for each pair of colliding bodies."""
        model = robot.model
        depths = {}
        for contact in robot.data.contact:
            if contact.dist >= -0.001:
                continue
            bodies = tuple(sorted(int(model.geom_bodyid[g]) for g in contact.geom))
            depths[bodies] = max(depths.get(bodies, 0.0), -float(contact.dist))
        for (first, second), depth in depths.items():
            first_name = model.body(first).name or f"body {first}"
            second_name = model.body(second).name or f"body {second}"
            self.record(
                "WARN",
                "INITIAL_CONTACT",
                f"{first_name} and {second_name} overlap by {depth * 1000:.2f} mm in the neutral pose.",
                "Review collision shapes, joint origins and the starting pose before relying on motion results.",
            )

    def static(self, source, config):
        limit = config.get("torque_limit", 5.0)
        with TopologyRobot(source, torque_limit=limit) as robot:
            self.report["model"] = robot.metadata()
            self.record(
                "PASS",
                "MODEL",
                f"{robot.format.upper()}, {len(robot.names)} hinges, "
                f"{robot.model.body_mass.sum():.3f} kg in the anchored fixture.",
            )
            self.report["fixture"] = {
                "default_effort_nm": limit,
                "unlimited_hinge_range_rad": [-float(np.pi), float(np.pi)],
            }
            fits = self.drives(robot)
            if not self.feet(robot, config):
                return
        backend = self.report["backend"] if fits else "mujoco"
        with TopologyRobot(
            source, feet=config["feet"], torque_limit=limit, backend=backend
        ) as robot:
            self.initial_contacts(robot)
            self.report["floating_mass_kg"] = float(robot.model.body_mass.sum())
            tilt = float(np.degrees(np.arccos(np.clip(robot.data.xmat[1, 8], -1, 1))))
            if robot.data.qpos[2] <= 0 or tilt >= 5:
                self.record(
                    "FAIL",
                    "BASE_POSE",
                    f"Base height {robot.data.qpos[2]:.3f} m, tilt {tilt:.2f} deg.",
                    "Start upright with the pelvis above level ground and +Z up.",
                )
            else:
                self.record(
                    "PASS",
                    "BASE_POSE",
                    f"Floating base at {robot.data.qpos[2]:.3f} m, tilt {tilt:.2f} deg.",
                )
            if robot.manager:
                self.record(
                    "PASS",
                    "VIRTUAL_CAN",
                    "Virtual drives initialized at the calibrated home pose.",
                )

    def trials(self, source, config, out):
        ready = self.report["passed"]
        backend = self.report["backend"]
        for task, requested in self.report["requested"].items():
            if not requested:
                self.record("SKIPPED", task.upper(), f"Use --{task} to run this trial.")
                continue
            if not ready:
                self.record(
                    "BLOCKED",
                    task.upper(),
                    "Static inspection failed.",
                    "Resolve the diagnostics above and retry.",
                )
                continue
            try:
                if task == "support":
                    result = topology_report.run_trial(
                        source,
                        backend,
                        "balance",
                        out / task,
                        config["feet"],
                        torque_limit=config.get("torque_limit", 5.0),
                        local_paths=False,
                    )
                    detail = "Six-second support"
                    fix = "Check foot loads, contact geometry and effort limits."
                else:
                    trial_config = dict(config, model=Path(config["model"]).name)
                    result = portable_walk.run_config(
                        source, trial_config, backend, out / task
                    )
                    detail = f"{len(result['steps'])} measured steps, {result['distance_m'] * 1000:.1f} mm"
                    fix = "Review knee seeds, crouch and tracking gains against the trace."
                    if not result["checks"]["upright"]:
                        fix = (
                            "Check support and clipping in --diagnostics. Try a lower kp "
                            "with a matched kd on a separate profile and repeat the walk."
                        )
                    elif not result["checks"]["forward"]:
                        fix = "Compare foot travel and slip before changing gains or crouch."
                detail += f", peak tilt {result['peak_tilt_deg']:.3f} deg."
                failed = [k for k, v in result["checks"].items() if not v]
                if failed:
                    self.record(
                        "FAIL", task.upper(), f"{detail} Failed checks {failed}.", fix
                    )
                else:
                    self.record("PASS", task.upper(), detail)
            except (ValueError, RuntimeError, OSError, np.linalg.LinAlgError) as error:
                self.record(
                    "FAIL",
                    task.upper(),
                    _diagnostic(error)[1],
                    "Check contact stability, gains and drive limits for this trial.",
                )


def _write_profile(path, source, config):
    path = Path(path)
    if path.suffix.lower() not in (".yaml", ".yml"):
        raise ModelIssue(
            "PROFILE_PATH",
            "Expected a .yaml or .yml output.",
            "Choose a new YAML file.",
        )
    path.parent.mkdir(parents=True, exist_ok=True)
    profile = dict(config)
    if str(source) not in MODELS:
        profile["model"] = Path(
            os.path.relpath(Path(source).resolve(), path.parent.resolve())
        ).as_posix()
    profile.setdefault("feet", [None, None])
    profile.setdefault("seed", {})
    try:
        with path.open("x", encoding="utf-8") as stream:
            stream.write(
                "# Review left/right feet and knee bends in radians before use.\n"
            )
            yaml.safe_dump(profile, stream, sort_keys=False)
    except FileExistsError:
        raise ModelIssue(
            "PROFILE_EXISTS",
            f"{path.name} already exists.",
            "Choose a new --write-profile path.",
        )


def inspect_model(
    model=None,
    *,
    profile=None,
    feet=None,
    backend="mujoco",
    support=False,
    walk=False,
    write_profile=None,
    auto=False,
    out="runs/inspect",
):
    """Inspect a model or a walking profile. Static inspection writes nothing by default."""
    if (model is None) == (profile is None) or backend not in ("mujoco", "virtual_can"):
        raise ValueError("Supply exactly one model or profile and a supported backend.")
    if auto:
        if profile is not None or not write_profile or feet is not None:
            raise ValueError(
                "Automatic adaptation requires a model and --write-profile without foot overrides"
            )
        if Path(write_profile).exists():
            raise ValueError("Choose a new --write-profile path")
        support = walk = True
    check = Inspection(backend, support, walk)
    trials_done = False
    source, config = None, {}
    try:
        if profile is not None or str(model) in MODELS:
            try:
                source, config = portable_walk.load_profile(
                    profile if profile is not None else model
                )
            except (ValueError, yaml.YAMLError) as error:
                mark = getattr(error, "problem_mark", None)
                reason = (
                    f"Invalid YAML at line {mark.line + 1}, column {mark.column + 1}"
                    if mark
                    else str(error)
                )
                raise ModelIssue(
                    "PROFILE",
                    reason,
                    "Check the model, feet, seed and optional positive gains.",
                )
        else:
            source = Path(model)
            config = {"model": source.name}
        if feet is not None:
            config["feet"] = list(feet)
        if auto:
            path = MODELS.get(str(source), Path(source))
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            registry = yaml.safe_load(
                (portable_walk.PROFILES / "adaptation.yaml").read_text()
            )
            template = registry.get(digest, {}).get(backend)
            config = {"model": config["model"], **(template or {})}
            check.report["adaptation"] = {
                "source_sha256": digest,
                "method": "catalog" if template else "inference",
            }
        check.static(source, config)
        if auto:
            trials_done = True
            check.trials(source, config, Path(out))
            if check.report["passed"]:
                _write_profile(write_profile, source, config)
                check.record(
                    "PASS",
                    "PROFILE_WRITTEN",
                    f"Validated and saved {Path(write_profile).name}.",
                )
            else:
                check.record(
                    "BLOCKED",
                    "PROFILE_WRITE",
                    "Automatic validation failed.",
                    "Review the diagnostics and retry.",
                )
            return check.report
        if write_profile is not None:
            if check.report["passed"] or "feet" not in config:
                _write_profile(write_profile, source, config)
                check.record(
                    "PASS",
                    "PROFILE_WRITTEN",
                    f"Created {Path(write_profile).name}. Review before use.",
                )
            else:
                check.record(
                    "BLOCKED",
                    "PROFILE_WRITE",
                    "Profile validation failed.",
                    "Correct the reported errors first.",
                )
    except (
        ValueError,
        KeyError,
        RuntimeError,
        ET.ParseError,
        OSError,
        OverflowError,
        np.linalg.LinAlgError,
    ) as error:
        check.fail(error)
    if not trials_done:
        check.trials(source, config, Path(out))
    return check.report
