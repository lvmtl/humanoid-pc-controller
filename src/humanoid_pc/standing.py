"""Free-base double-stance simulation for Finch 12."""

import xml.etree.ElementTree as ET
from math import atan2, cos, exp, hypot, sin, tan

import mujoco as mj
import numpy as np
import yaml

from .kinematics import leg_ik
from .robot import DEFAULT_CONFIG, Simulation

SIDES = ("left", "right")
DT = 0.002


def floating_xml():
    root = ET.parse(DEFAULT_CONFIG.with_suffix(".xml")).getroot()
    root.set("model", "Finch 12 free")
    root.find("option").set("gravity", "0 0 -9.81")
    root.find("default/geom").attrib.update(
        contype="1",
        conaffinity="0",
        condim="3",
        friction="1 .005 .0001",
        solref=".008 1",
    )
    root.find("worldbody/geom").attrib.update(
        name="ground", contype="0", conaffinity="1"
    )
    root.find("worldbody/camera").attrib.update(
        pos="1.24 -1.88 .89", xyaxes=".84 .55 0 -.065 .1 .99", fovy="37"
    )
    ET.SubElement(
        root.find("worldbody"),
        "light",
        pos="0 2 2",
        dir="0 -1 -1",
        diffuse=".4 .45 .55",
        castshadow="false",
    )
    body = root.find("worldbody/body")
    body.insert(0, ET.Element("freejoint", name="base"))
    for side in SIDES:
        foot = body.find(f".//body[@name='{side}_ankle']")
        foot.find("geom[@type='box']").set("name", side + "_sole")
        ET.SubElement(
            foot,
            "site",
            name=side + "_center",
            pos=".044 0 -.095",
            size=".002",
            rgba="0 0 0 0",
        )
    return ET.tostring(root, encoding="unicode")


class FloatingPlant(Simulation):
    def __init__(self, xml=None):
        self.model = m = mj.MjModel.from_xml_string(
            floating_xml() if xml is None else xml
        )
        self.mj = mj
        self.data = mj.MjData(m)
        self.has_imu = True
        self.names = tuple(m.actuator(i).name for i in range(m.nu))
        self.qids = [m.joint(n).qposadr[0] for n in self.names]
        self.vids = [m.joint(n).dofadr[0] for n in self.names]
        self.aids = list(range(m.nu))
        mj.mj_forward(m, self.data)


class Attitude:
    """Complementary filter. Radians, acceleration in m/s² and gyro in rad/s."""

    def __init__(self):
        self.roll = self.pitch = self.yaw = 0.0

    def update(self, imu, dt):
        ax, ay, az = imu.acceleration
        gx, gy, gz = imu.angular_velocity
        if not all(np.isfinite([ax, ay, az, gx, gy, gz, dt])) or not 0 < dt <= 0.1:
            raise ValueError("invalid IMU sample or interval")
        r, p = self.roll, self.pitch
        if abs(p) > 1.45:
            raise RuntimeError("attitude outside standing envelope")
        spin = sin(r) * gy + cos(r) * gz
        self.roll += dt * (gx + tan(p) * spin)
        self.pitch += dt * (cos(r) * gy - sin(r) * gz)
        self.yaw += dt * spin / cos(p)
        if abs(hypot(ax, ay, az) - 9.81) < 0.65:
            w = 1 - exp(-dt / 0.8)
            self.roll += w * (atan2(ay, az) - self.roll)
            self.pitch += w * (atan2(-ax, hypot(ay, az)) - self.pitch)
        return self.roll, self.pitch, self.yaw


def reference(t):
    u = min(1.0, max(0.0, (t - 0.4) / 2.0))
    s = u**3 * (10 + u * (-15 + 6 * u))
    height = 0.45 + 0.142 * s
    leg = leg_ik(-0.034, -height)
    return np.tile([-0.18 * (1 - s), -0.25 * (1 - s), 0.0, *leg], 2)


class Transmission:
    """Ideal 3:1 leg reduction. Motor-side q = ratio * joint q."""

    def __init__(self, plant):
        self.plant = plant
        self.data = plant.data
        self.ratio = np.tile([1.0, 1.0, 1.0, 3.0, 3.0, 3.0], 2)

    @property
    def q(self):
        return self.plant.q * self.ratio

    @property
    def dq(self):
        return self.plant.dq * self.ratio

    def advance(self, motor_torque):
        self.plant.advance(motor_torque * self.ratio)


class Stand:
    def __init__(self, backend="mujoco"):
        if backend not in ("mujoco", "virtual_can"):
            raise ValueError("unknown standing backend")
        self.backend = backend
        self.closed = False
        self.plant = FloatingPlant()
        m, d = self.plant.model, self.plant.data
        self.m, self.d = m, d
        self.imu = Attitude()
        self.mass = m.body_mass.sum()
        self.weight = self.mass * 9.81
        self.body = m.body("torso").id
        self.feet = [m.body(side + "_ankle").id for side in SIDES]
        self.soles = [m.geom(side + "_sole").id for side in SIDES]
        self.jac = np.zeros((3, m.nv))
        self.kp = np.tile([65, 65, 30, 450, 530, 500], 2)
        self.kd = np.tile([5, 5, 3, 35, 32, 32], 2)
        self.limit = np.tile([16, 16, 16, 45, 45, 45], 2)
        self.manager = None
        if backend == "virtual_can":
            from .virtual_can import MotorManager

            gearbox = Transmission(self.plant)
            joints = yaml.safe_load(DEFAULT_CONFIG.read_text())["joints"]
            self.ratio = gearbox.ratio
            for j, r in zip(joints.values(), self.ratio, strict=True):
                j["range"] = [v * r for v in j["range"]]
                j["max_speed"] = min(30.0, j["max_speed"] * r)
                j["max_torque"] /= r
            self.manager = MotorManager(gearbox, joints)
        d.qpos[:3] = [0.034, 0.0, 0.545]
        d.qpos[self.plant.qids] = reference(0)
        mj.mj_forward(m, d)

    @property
    def com(self):
        return self.d.subtree_com[self.body].copy()

    def support(self):
        points = []
        other = False
        forces = np.zeros(2)
        wrench = np.zeros(6)
        for i, c in enumerate(self.d.contact):
            if not any(g in c.geom for g in self.soles):
                other = True
            for side, g in enumerate(self.soles):
                if g in c.geom:
                    mj.mj_contactForce(self.m, self.d, i, wrench)
                    forces[side] += wrench[0]
                    if wrench[0] > 1e-4:
                        points.append(tuple(c.pos[:2]))
        return forces, points, other

    def forces(self):
        return self.support()[0]

    def control(self):
        m, d = self.m, self.d
        imu = self.plant.imu()
        _, pitch, _ = self.imu.update(imu, DT)
        com = self.com
        centers = d.site_xpos[[m.site(side + "_center").id for side in SIDES]]
        center = centers.mean(axis=0)
        cop = np.clip(
            com[0] + 0.18 * pitch + 0.055 * imu.angular_velocity[1],
            center[0] - 0.085,
            center[0] + 0.085,
        )
        ff = d.qfrc_bias.copy()
        left, right = self.forces()
        # Roll positive tilts the torso to the right. Transfer load to the right sole.
        share = 0.5
        if min(left, right) > 1:
            share = np.clip(
                0.5
                - 0.45 * self.imu.roll
                - 0.04 * imu.angular_velocity[0]
                - 0.02 * (left - right) / self.weight,
                0.35,
                0.65,
            )
        for foot, portion in zip(self.feet, (share, 1 - share), strict=True):
            point = np.array([cop, d.xpos[foot, 1], 0.0])
            mj.mj_jac(m, d, self.jac, None, point, foot)
            ff -= self.jac[2] * self.weight * portion
        if self.manager and self.manager.ticks:
            q, dq = self.manager.q / self.ratio, self.manager.dq / self.ratio
        else:
            q, dq = self.plant.q, self.plant.dq
        tau = ff[self.plant.vids] + self.kp * (reference(d.time) - q) - self.kd * dq
        return np.clip(tau, -self.limit, self.limit)

    def step(self):
        if self.closed:
            raise RuntimeError("standing session closed")
        try:
            self._advance()
        except Exception:
            self.close()
            raise

    def _advance(self):
        tau = self.control()
        if not np.all(np.isfinite(tau)):
            raise RuntimeError("invalid torque")
        if self.manager:
            self.manager.advance(tau / self.ratio)
        else:
            self.plant.advance(tau)

        if self.d.qpos[2] < 0.38 or self.d.xmat[self.body, 8] < 0.75:
            raise RuntimeError("fall detected")

    def close(self):
        self.closed = True
        if self.manager:
            self.manager.stop()
        self.d.ctrl[:] = 0

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
