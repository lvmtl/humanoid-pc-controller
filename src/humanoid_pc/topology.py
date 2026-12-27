"""Model-independent simulation interface for serial and branched hinge trees."""

import hashlib
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml

from .bench.damiao import Profile
from .virtual_can import MotorManager

OPEN_MODELS = Path(__file__).with_name("assets") / "open_models"
MODELS = {
    "op3": OPEN_MODELS / "op3" / "op3.xml",
    "berkeley-lite": OPEN_MODELS / "lite" / "lite.urdf",
}


class ModelIssue(ValueError):
    """A model contract violation with a stable diagnostic code and remedy."""

    def __init__(self, code, message, fix):
        super().__init__(message)
        self.code = code
        self.fix = fix


def _urdf_limits(root):
    """Check the original bounds before the importer can discard a reversed pair."""
    limits = {}
    for joint in root.findall("joint"):
        name = joint.get("name")
        if joint.find("mimic") is not None:
            raise ModelIssue(
                "MIMIC",
                f"{name}: mimic joints require a dedicated adapter",
                "Use a model with independent actuated hinges.",
            )
        limit = joint.find("limit")
        if joint.get("type") != "revolute" or limit is None:
            continue
        if "lower" in limit.attrib or "upper" in limit.attrib:
            try:
                lo, hi = float(limit.attrib["lower"]), float(limit.attrib["upper"])
            except (ValueError, KeyError):
                lo = hi = np.nan
            if not np.isfinite([lo, hi]).all() or lo >= hi:
                raise ModelIssue(
                    "JOINT_RANGE",
                    f"{name}: invalid URDF limits [{limit.get('lower')}, {limit.get('upper')}]",
                    "Set both finite joint limits in radians with lower < upper.",
                )
        if "effort" in limit.attrib:
            try:
                limits[name] = float(limit.get("effort"))
            except ValueError:
                limits[name] = np.nan
            if not np.isfinite(limits[name]) or limits[name] <= 0:
                raise ModelIssue(
                    "EFFORT",
                    f"{name}: invalid effort limit",
                    "Set a finite positive effort limit in Nm.",
                )
    return limits


def transmission_ratios(limits):
    return np.maximum(1.0, np.ceil(limits / Profile.load().t_max))


def leg_chain(model, foot):
    """Joint names on the root-to-foot path, excluding the floating root."""
    chain = []
    while foot > 0:
        start = model.body_jntadr[foot]
        chain.append(
            [
                model.joint(i).name
                for i in range(start, start + model.body_jntnum[foot])
                if model.jnt_type[i] == mj.mjtJoint.mjJNT_HINGE
            ]
        )
        foot = model.body_parentid[foot]
    return [name for group in reversed(chain) for name in group]


def sole_bottom(model, data, body):
    """Lowest point of a supported collision shape in world coordinates."""
    bottoms = []
    name = model.body(body).name
    for g in np.flatnonzero(model.geom_bodyid == body):
        # The fixture floor uses collision bit 1 in both masks.
        if not ((model.geom_contype[g] | model.geom_conaffinity[g]) & 1):
            continue
        axis = data.geom_xmat[g].reshape(3, 3)[2]
        size = model.geom_size[g]
        kind = mj.mjtGeom(model.geom_type[g])
        if kind == mj.mjtGeom.mjGEOM_BOX:
            extent = abs(axis) @ size
        elif kind == mj.mjtGeom.mjGEOM_SPHERE:
            extent = size[0]
        elif kind == mj.mjtGeom.mjGEOM_CYLINDER:
            extent = size[0] * np.linalg.norm(axis[:2]) + size[1] * abs(axis[2])
        else:
            raise ModelIssue(
                "SOLE_SHAPE",
                f"{name}: unsupported {kind.name} collider",
                "Use boxes, cylinders or spheres for sole collisions.",
            )
        bottoms.append(data.geom_xpos[g, 2] - extent)
    if not bottoms:
        raise ModelIssue(
            "SOLE_MISSING",
            f"{name}: no active sole collision geometry",
            "Select the body carrying the collider or add a foot collision shape.",
        )
    return float(min(bottoms))


class MotorTransmission:
    """Ideal gearing and encoder zero relative to a calibrated home pose."""

    def __init__(self, robot, ratio):
        self.robot, self.ratio = robot, ratio
        self.data = robot.data

    @property
    def q(self):
        return (self.robot.position - self.robot.home) * self.ratio

    @property
    def dq(self):
        return self.data.qvel[self.robot.vids] * self.ratio

    def advance(self, torque):
        self.robot.advance(torque * self.ratio)


class TopologyRobot:
    """Named joint torque control with compiled MuJoCo kinematics.

    The tracking fixture anchors the root and excludes contact forces. It tests
    motion and dynamics independently of robot-specific locomotion policies.
    """

    def __init__(self, source, *, torque_limit=5.0, feet=None, backend="mujoco"):
        self.path = MODELS.get(str(source), Path(source))
        self.feet = feet
        if backend not in ("mujoco", "virtual_can"):
            raise ValueError("unknown backend")
        self.backend = backend
        self.manager = None
        self.closed = False
        if not np.isfinite(torque_limit) or torque_limit <= 0:
            raise ValueError("torque limit must be positive and finite")
        root = ET.parse(self.path).getroot()
        if root.tag not in ("robot", "mujoco"):
            raise ValueError("expected URDF or MJCF")
        self.format = "urdf" if root.tag == "robot" else "mjcf"
        limits = _urdf_limits(root) if self.format == "urdf" else {}
        self.effort_sources = set(limits)
        spec = mj.MjSpec.from_file(str(self.path))
        if spec.equalities or spec.tendons:
            raise ModelIssue(
                "COUPLING",
                "Coupled joints and tendons require a dedicated adapter",
                "Export independent scalar hinges for this benchmark.",
            )
        free_joints = [j for j in spec.joints if j.type == mj.mjtJoint.mjJNT_FREE]
        if len(free_joints) > 1:
            raise ModelIssue(
                "FREE_ROOT",
                "Multiple free joints",
                "Export one robot with at most one free root.",
            )
        for key in list(spec.keys):
            spec.delete(key)
        for actuator in list(spec.actuators):
            spec.delete(actuator)
        for joint in list(spec.joints):
            if joint.type == mj.mjtJoint.mjJNT_FREE:
                if feet is None:
                    spec.delete(joint)
            elif joint.type != mj.mjtJoint.mjJNT_HINGE or not joint.name:
                raise ModelIssue(
                    "JOINT_TYPE",
                    f"{joint.name or '(unnamed)'}: expected a named scalar hinge",
                    "Use named hinge joints and at most one free root.",
                )
            elif (
                joint.limited == mj.mjtLimited.mjLIMITED_TRUE
                or (joint.limited == mj.mjtLimited.mjLIMITED_AUTO and any(joint.range))
            ) and (
                not np.isfinite(joint.range).all() or joint.range[0] >= joint.range[1]
            ):
                raise ModelIssue(
                    "JOINT_RANGE",
                    f"{joint.name}: invalid hinge range {list(map(float, joint.range))}",
                    "Set finite joint limits with lower < upper.",
                )
        if feet is not None:
            if len(spec.worldbody.bodies) != 1:
                raise ModelIssue(
                    "ROOT_COUNT",
                    "Floating support requires one root body",
                    "Export one robot without scenery or extra roots.",
                )
            root_body = spec.worldbody.bodies[0]
            if not any(j.type == mj.mjtJoint.mjJNT_FREE for j in spec.joints):
                root_body.add_freejoint()
            spec.worldbody.add_geom(
                name="benchmark_floor",
                type=mj.mjtGeom.mjGEOM_PLANE,
                size=[0, 0, 0.1],
                friction=[1, 0.005, 0.0001],
            )
        names = [
            joint.name for joint in spec.joints if joint.type != mj.mjtJoint.mjJNT_FREE
        ]
        if not names or len(set(names)) != len(names):
            raise ModelIssue(
                "JOINT_NAMES",
                "Expected one or more uniquely named joints",
                "Give every hinge a unique name.",
            )
        self.limits = np.array([limits.get(name, torque_limit) for name in names])
        if not np.isfinite(self.limits).all() or min(self.limits) <= 0:
            raise ValueError("invalid effort limits")
        for name, cap in zip(names, self.limits, strict=True):
            spec.add_actuator(
                name=name,
                trntype=mj.mjtTrn.mjTRN_JOINT,
                target=name,
                gear=[1, 0, 0, 0, 0, 0],
                gaintype=mj.mjtGain.mjGAIN_FIXED,
                gainprm=[1, 0, 0, 0, 0, 0, 0, 0, 0, 0],
                biastype=mj.mjtBias.mjBIAS_NONE,
                dyntype=mj.mjtDyn.mjDYN_NONE,
                ctrllimited=1,
                ctrlrange=[-cap, cap],
            )
        self.model = m = spec.compile()
        # URDF exports without reflected rotor inertia can amplify MIT-frame
        # quantization in very light joints. Apply a common actuator fixture
        # on both backends, preserving any larger native armature or damping.
        for joint in spec.joints:
            if joint.type == mj.mjtJoint.mjJNT_HINGE:
                index = m.joint(joint.name).dofadr[0]
                m.dof_armature[index] = max(m.dof_armature[index], 0.005)
                m.dof_damping[index] = max(m.dof_damping[index], 0.05)
        if (m.nq, m.nv) != (
            len(names) + (7 if feet else 0),
            len(names) + (6 if feet else 0),
        ):
            raise ValueError("unexpected generalized coordinates")
        m.opt.timestep = 0.002
        m.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
        if feet is None:
            m.opt.disableflags |= int(mj.mjtDisableBit.mjDSBL_CONTACT)
        self.data = d = mj.MjData(m)
        self.names = tuple(names)
        self.qids = np.array([m.joint(n).qposadr[0] for n in names])
        self.vids = np.array([m.joint(n).dofadr[0] for n in names])
        self.bounds = np.array(
            [
                m.joint(n).range if m.joint(n).limited[0] else [-np.pi, np.pi]
                for n in names
            ]
        )
        margin = np.minimum(0.025, (self.bounds[:, 1] - self.bounds[:, 0]) * 0.25)
        if np.any(margin <= 0) or not np.isfinite(self.bounds).all():
            raise ValueError("invalid hinge range")
        self.home = np.clip(
            d.qpos[self.qids], self.bounds[:, 0] + margin, self.bounds[:, 1] - margin
        )
        if feet:
            if (
                len(feet) != 2
                or feet[0] == feet[1]
                or m.jnt_type[0] != mj.mjtJoint.mjJNT_FREE
            ):
                raise ValueError("expected two different feet and a free root")
            self.foot_ids = [m.body(n).id for n in feet]
            self.floor = m.geom("benchmark_floor").id
        self.reset()
        self.mass = np.zeros((m.nv, m.nv))
        if backend == "virtual_can":
            self.ratio = transmission_ratios(self.limits)
            joint_specs = {}
            mapping = {}
            for i, n in enumerate(names):
                joint_specs[n] = {
                    "range": (self.bounds[i] - self.home[i]) * self.ratio[i],
                    "max_torque": self.limits[i] / self.ratio[i],
                    "max_speed": 30.0,
                }
                mapping[n] = {
                    "bus": f"bus{i // 6}",
                    "motor_id": i % 6 + 1,
                    "feedback_id": i % 6 + 17,
                    "direction": 1,
                    "encoder_bias": 0.0,
                }
            with tempfile.TemporaryDirectory() as temp:
                path = Path(temp) / "mapping.yaml"
                path.write_text(yaml.safe_dump(mapping))
                self.manager = MotorManager(
                    MotorTransmission(self, self.ratio), joint_specs, path
                )

    def reset(self):
        if self.manager:
            raise RuntimeError("create a fresh session to reset virtual CAN")
        mj.mj_resetData(self.model, self.data)
        self.data.qpos[self.qids] = self.home
        mj.mj_forward(self.model, self.data)
        if self.feet:
            m, d = self.model, self.data
            bottoms = [sole_bottom(m, d, body) for body in self.foot_ids]
            d.qpos[2] -= min(bottoms) - 0.001
            mj.mj_forward(m, d)

    @property
    def position(self):
        return self.data.qpos[self.qids].copy()

    def step(self, targets):
        if self.closed:
            raise RuntimeError("robot session closed")
        if set(targets) != set(self.names):
            raise ValueError("expected exactly one target per joint")
        q = np.array([targets[n] for n in self.names], dtype=float)
        if (
            not np.isfinite(q).all()
            or np.any(q < self.bounds[:, 0])
            or np.any(q > self.bounds[:, 1])
        ):
            raise ValueError("invalid joint target")
        m, d = self.model, self.data
        try:
            mj.mj_fullM(m, d, self.mass)
        except TypeError:
            mj.mj_fullM(m, self.mass, d.qM)
        # Computed-torque PD, including the model's passive damping.
        position, velocity = self.position, d.qvel[self.vids]
        if self.manager and self.manager.ticks:
            position = self.home + self.manager.q / self.ratio
            velocity = self.manager.dq / self.ratio
        acc = 100 * (q - position) - 20 * velocity
        acceleration = np.zeros(m.nv)
        acceleration[self.vids] = acc
        force = self.mass @ acceleration + d.qfrc_bias - d.qfrc_passive
        if self.feet:
            # Approximate static support forces at the measured CoM projection.
            com = d.subtree_com[1]
            cop = com[:2] + 0.04 * d.qvel[:2]
            jac = np.zeros((3, m.nv))
            for foot in self.foot_ids:
                point = np.array([cop[0], d.xpos[foot, 1], 0.0])
                mj.mj_jac(m, d, jac, None, point, foot)
                force -= jac[2] * (m.body_mass.sum() * 9.81 / 2)
        tau = np.clip(force[self.vids], -self.limits, self.limits)
        if self.manager:
            self.manager.advance(tau / self.ratio)
        else:
            self.advance(tau)
        return self.position

    def advance(self, torque):
        m, d = self.model, self.data
        d.ctrl[:] = torque
        mj.mj_step(m, d)
        mj.mj_forward(m, d)
        if np.any(d.warning.number) or not np.isfinite(d.qpos).all():
            raise RuntimeError("simulation fault")

    def close(self):
        self.closed = True
        if self.manager:
            self.manager.stop()
        self.data.ctrl[:] = 0

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

    def jacobian(self, body):
        jac = np.zeros((3, self.model.nv))
        mj.mj_jacBody(self.model, self.data, jac, None, self.model.body(body).id)
        return jac[:, self.vids]

    def solve_position(self, body, target, *, iterations=100):
        """Damped least-squares position IK for a named body, without stepping."""
        target = np.asarray(target, dtype=float)
        if target.shape != (3,) or not np.isfinite(target).all():
            raise ValueError("expected finite XYZ target")
        m, d = self.model, self.data
        q0 = d.qpos.copy()
        try:
            for _ in range(iterations):
                error = target - d.body(body).xpos
                if np.linalg.norm(error) < 1e-5:
                    break
                jac = self.jacobian(body)
                delta = jac.T @ np.linalg.solve(jac @ jac.T + 1e-5 * np.eye(3), error)
                d.qpos[self.qids] = np.clip(
                    self.position + np.clip(delta, -0.1, 0.1),
                    self.bounds[:, 0],
                    self.bounds[:, 1],
                )
                mj.mj_forward(m, d)
            return dict(zip(self.names, self.position, strict=True)), float(
                np.linalg.norm(target - d.body(body).xpos)
            )
        finally:
            d.qpos[:] = q0
            mj.mj_forward(m, d)

    def metadata(self):
        return {
            "source": self.path.name,
            "format": self.format,
            "joint_count": len(self.names),
            "joint_names": list(self.names),
            "mass_kg": float(self.model.body_mass.sum()),
            "bodies": self.model.nbody - 1,
            "source_sha256": hashlib.sha256(self.path.read_bytes()).hexdigest(),
        }
