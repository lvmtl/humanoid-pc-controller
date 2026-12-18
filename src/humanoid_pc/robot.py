from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from ._core import Controller, Joint

DEFAULT_CONFIG = Path(__file__).with_name("assets") / "finch.yaml"


class UniqueLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        if len(result) != len(node.value):
            raise ValueError("duplicate YAML key")
        return result


@dataclass(frozen=True)
class State:
    time: float
    position: dict[str, float]
    velocity: dict[str, float]
    torque: dict[str, float]


class Mock:
    """Independent rotors with inertia 0.1 kg m² and viscous damping."""

    def __init__(self, n, dt):
        self.q, self.dq, self.bias = np.zeros((3, n))
        self.dt = dt

    def advance(self, tau):
        self.dq += (tau - 0.4 * self.dq) * self.dt / 0.1
        self.q += self.dt * self.dq


class Simulation:
    def __init__(self, path, joints, dt):
        import mujoco as mj

        self.mj = mj
        m = self.model = mj.MjModel.from_xml_path(str(path))
        self.data = mj.MjData(m)
        if not (m.nq == m.nv == m.nu == m.njnt == len(joints)):
            raise ValueError("expected one hinge and one motor per joint, fixed base")
        m.opt.timestep = dt
        self.qids, self.vids, self.aids = [], [], []
        for name, spec in joints.items():
            try:
                j = m.joint(name)
                a = m.actuator(name)
            except KeyError as error:
                raise ValueError(f"missing joint or motor: {name}") from error
            if (
                j.type[0] != mj.mjtJoint.mjJNT_HINGE
                or not j.limited[0]
                or not np.allclose(j.range, spec["range"], rtol=0, atol=1e-7)
            ):
                raise ValueError(f"hinge or range mismatch: {name}")
            if (
                a.trntype[0] != mj.mjtTrn.mjTRN_JOINT
                or a.trnid[0] != j.id
                or a.gear[0] != 1
                or a.gaintype[0] != mj.mjtGain.mjGAIN_FIXED
                or a.gainprm[0] != 1
                or a.biastype[0] != mj.mjtBias.mjBIAS_NONE
                or a.dyntype[0] != mj.mjtDyn.mjDYN_NONE
                or a.ctrllimited[0]
                or a.forcelimited[0]
            ):
                raise ValueError(f"expected direct unit torque motor: {name}")
            self.qids.append(j.qposadr[0])
            self.vids.append(j.dofadr[0])
            self.aids.append(a.id)
        mj.mj_forward(m, self.data)

    @property
    def q(self):
        return self.data.qpos[self.qids]

    @property
    def dq(self):
        return self.data.qvel[self.vids]

    @property
    def bias(self):
        return self.data.qfrc_bias[self.vids]

    def advance(self, tau):
        self.data.ctrl[self.aids] = tau
        self.mj.mj_step(self.model, self.data)
        self.mj.mj_forward(self.model, self.data)
        if np.any(self.data.warning.number):
            raise RuntimeError("MuJoCo warning detected")


class Robot:
    """One synchronous step per command. Recreate the instance after a state fault."""

    def __init__(self, config=DEFAULT_CONFIG, backend="mujoco"):
        path = Path(config)
        spec = yaml.load(path.read_text(encoding="utf8"), Loader=UniqueLoader)
        if not isinstance(spec, dict) or set(spec) != {"model", "frequency", "joints"}:
            raise ValueError("expected model, frequency and joints")
        f = spec["frequency"]
        if type(f) is not int or not 1 <= f <= 10000:
            raise ValueError("invalid frequency")
        self.frequency = f
        self.dt = 1 / f
        joints = spec["joints"]
        if not isinstance(joints, dict) or not all(
            isinstance(k, str) and k.isidentifier() for k in joints
        ):
            raise ValueError("invalid joint names")
        self.names = tuple(joints)
        params = []
        for name, j in joints.items():
            if not isinstance(j, dict) or set(j) != {
                "range",
                "kp",
                "kd",
                "max_torque",
                "max_speed",
            }:
                raise ValueError(f"invalid joint fields: {name}")
            if not isinstance(j["range"], list) or len(j["range"]) != 2:
                raise ValueError(f"invalid range: {name}")
            values = [*j["range"], j["kp"], j["kd"], j["max_torque"], j["max_speed"]]
            if any(type(v) not in (int, float) for v in values):
                raise ValueError(f"expected numeric parameters: {name}")
            params.append(Joint(*values))
        self._core = Controller(params)
        if backend == "mock":
            self.backend = Mock(len(joints), self.dt)
        elif backend == "mujoco":
            self.backend = Simulation(path.parent / spec["model"], joints, self.dt)
        else:
            raise ValueError("backend must be mock or mujoco")
        self._tau = np.zeros(len(joints))
        self._ticks = 0
        self.fault = None
        self._compute(self.backend.q)

    def _compute(self, goal):
        b = self.backend
        return np.array(self._core.compute(b.q, b.dq, goal, b.bias))

    def get_state(self) -> State:
        def named(x):
            return dict(zip(self.names, map(float, x), strict=True))

        return State(
            self._ticks * self.dt,
            named(self.backend.q),
            named(self.backend.dq),
            named(self._tau),
        )

    def step(self, targets: Mapping[str, float]) -> State:
        if self.fault:
            raise RuntimeError(f"latched fault: {self.fault}")
        if set(targets) != set(self.names):
            raise ValueError("provide exactly one target per joint")
        goal = [float(targets[n]) for n in self.names]
        try:
            self._tau = self._compute(goal)
            self.backend.advance(self._tau)
            self._ticks += 1
            self._compute(goal)  # Validate the resulting state before returning it.
        except RuntimeError as error:
            self.fault = str(error)
            raise
        return self.get_state()
