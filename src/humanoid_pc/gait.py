"""Finch 18: free-base weight transfer and foot placement on a level plane."""

import xml.etree.ElementTree as ET
from math import atan2, hypot

import mujoco as mj
import numpy as np

from .kinematics import leg_ik
from .robot import DEFAULT_CONFIG
from .standing import (
    DT,
    SIDES,
    Attitude,
    FloatingPlant,
    Stand,
    Transmission,
    floating_xml,
)

HEIGHT = 0.565
SHIFT = 0.096
STEP = 0.14
LIFT = 0.055
DURATION = {"step": 6.5, "hold": 8.5, "march": 10.5}


def walking_xml():
    root = ET.fromstring(floating_xml())
    root.set("model", "Finch 18")
    root.find("worldbody/camera").attrib.update(
        pos="2.09 -1.51 1.12", xyaxes=".6 .8 0 -.16 .12 .98", fovy="35"
    )
    root.find("asset/texture").attrib.update(rgb1=".21 .27 .33", rgb2=".26 .32 .38")
    ET.SubElement(root.find("asset"), "material", name="teal", rgba=".03 .67 .65 1")
    actuators = root.find("actuator")
    actuators.clear()
    for side in SIDES:
        hip = root.find(f".//body[@name='{side}_hip']")
        ankle = root.find(f".//body[@name='{side}_ankle']")
        ankle.find("geom[@type='box']").set(
            "material", "signal" if side == "left" else "teal"
        )
        hip.insert(
            0,
            ET.Element("joint", name=side + "_hip_yaw", axis="0 0 1", range="-.65 .65"),
        )
        hip.insert(
            1,
            ET.Element(
                "joint", name=side + "_hip_roll", axis="1 0 0", range="-.65 .65"
            ),
        )
        ankle.insert(
            1,
            ET.Element(
                "joint", name=side + "_ankle_roll", axis="1 0 0", range="-.60 .60"
            ),
        )
        for link in (
            "shoulder",
            "elbow",
            "wrist",
            "hip_yaw",
            "hip_roll",
            "hip",
            "knee",
            "ankle",
            "ankle_roll",
        ):
            name = side + "_" + link
            ET.SubElement(actuators, "motor", name=name, joint=name)
    return ET.tostring(root, encoding="unicode")


def smooth(t):
    u = min(1.0, max(0.0, t))
    return u**3 * (10 + u * (-15 + 6 * u))


def plan(t, mode):
    # Pelvis and ankles relative to the initial ankle midpoint.
    if mode not in DURATION:
        raise ValueError("unknown gait")
    if mode == "hold":
        t -= min(2.0, max(0.0, t - 2.7))
    u = smooth((t - 0.3) / 1.6)
    sway = -SHIFT * u
    x = 0.034
    swing = [0.0, 0.0]
    lift = [0.0, 0.0]
    if mode != "march":
        swing[0] = (STEP if mode == "step" else 0) * smooth((t - 2.2) / 1.0)
        x += (STEP if mode == "step" else 0) * 0.5 * smooth((t - 2.15) / 1.65)
        sway += SHIFT * smooth((t - 3.55) / 1.6)
    else:
        sway += 2 * SHIFT * smooth((t - 3.55) / 2.2) - SHIFT * smooth((t - 7.4) / 1.6)
    lift[0] = LIFT * (smooth((t - 2.1) / 0.6) - smooth((t - 2.7) / 0.6))
    if mode == "march":
        lift[1] = LIFT * (smooth((t - 5.95) / 0.6) - smooth((t - 6.55) / 0.6))
    return x, sway, swing, lift


def target(t, mode):
    x, y, feet, lift = plan(t, mode)
    angles = []
    for i in range(2):
        h = HEIGHT - lift[i]
        roll = atan2(-y, h)
        leg = leg_ik(feet[i] - x, -hypot(h, y))
        angles.extend([0.0, -0.12, 0.0, 0.0, roll, *leg, -roll])
    return np.array(angles)


class Gait(Stand):
    def __init__(
        self, mode="step", backend="mujoco", *, xml=None, scale=1.0, effort=1.0
    ):
        if mode not in DURATION or backend not in ("mujoco", "virtual_can"):
            raise ValueError("unknown gait or backend")
        self.mode = mode
        self.scale = scale
        self.duration = DURATION[mode]
        self.backend = backend
        self.closed = False
        self.plant = FloatingPlant(xml or walking_xml())
        self.m = m = self.plant.model
        self.d = d = self.plant.data
        self.imu = Attitude()
        self.mass = m.body_mass.sum()
        self.weight = self.mass * 9.81
        self.body = m.body("torso").id
        self.feet = [m.body(s + "_ankle").id for s in SIDES]
        self.soles = [m.geom(s + "_sole").id for s in SIDES]
        self.centers = [m.site(s + "_center").id for s in SIDES]
        self.jac = np.zeros((3, m.nv))
        self.kp = np.tile([65, 65, 30, 250, 750, 620, 600, 540, 680], 2)
        self.kd = np.tile([5, 5, 3, 12, 42, 36, 30, 32, 36], 2)
        self.limit = np.tile([10, 10, 10, 30, 40, 40, 40, 40, 40], 2)
        self.kp = self.kp * effort
        self.kd = self.kd * effort
        self.limit = self.limit * min(effort, 1.0)
        self.manager = None
        if backend == "virtual_can":
            from .virtual_can import MotorManager

            gearbox = Transmission(self.plant)
            self.ratio = gearbox.ratio = np.tile(
                [1.0, 1.0, 1.0, 3.0, 4.0, 4.0, 4.0, 4.0, 4.0], 2
            )
            js = {}
            for i, name in enumerate(self.plant.names):
                js[name] = {
                    "range": m.joint(name).range * self.ratio[i],
                    "max_torque": 10.0,
                    "max_speed": 30.0,
                }
            self.manager = MotorManager(
                gearbox, js, DEFAULT_CONFIG.with_name("finch18_can.yaml")
            )
        d.qpos[:3] = np.array([0.034, 0.0, HEIGHT + 0.095]) * scale
        d.qpos[self.plant.qids] = target(0, mode)
        mj.mj_forward(m, d)
        self.previous = target(0, mode)
        self.zmp_goal = np.zeros(2)
        self.filtered = np.zeros(2)

    def clearance(self):
        """Lowest oriented sole corner, including pitch and roll."""
        return np.array(
            [
                self.d.geom_xpos[g, 2]
                - abs(self.d.geom_xmat[g, 6:]) @ self.m.geom_size[g]
                for g in self.soles
            ]
        )

    def contacts(self):
        f = np.zeros(2)
        mom = np.zeros(2)
        wrench = np.zeros(6)
        other = False
        for i, c in enumerate(self.d.contact):
            for j, sole in enumerate(self.soles):
                if sole in c.geom:
                    mj.mj_contactForce(self.m, self.d, i, wrench)
                    f[j] += wrench[0]
                    mom += c.pos[:2] * wrench[0]
                    break
            else:
                other = True
        return f, mom / f.sum() if f.sum() > 1 else None, other

    def control(self):
        t = self.d.time
        return self.track(
            target(t, self.mode), 0.5 + 0.5 * plan(t, self.mode)[1] / SHIFT
        )

    def balance_axes(self):
        return np.eye(2)

    def track(self, qref, left, zmp_ref=None):
        m, d = self.m, self.d
        imu = self.plant.imu()
        roll, pitch, _ = self.imu.update(imu, DT)
        vref = (qref - self.previous) / DT
        self.previous = qref
        centers = d.site_xpos[self.centers, :2]
        # The load schedule follows the lateral reference, never the measured tilt.
        left = np.clip(left, 0.0, 1.0)
        mid = left * centers[0] + (1 - left) * centers[1]
        gx, gy, _ = imu.angular_velocity
        axes = self.balance_axes()
        goal = self.com[:2] + self.scale * axes @ np.array(
            [0.18 * pitch + 0.055 * gy, -0.18 * roll - 0.055 * gx]
        )
        if zmp_ref is not None:
            goal += 0.35 * (zmp_ref - self.com[:2])
        _, zmp, _ = self.contacts()
        if zmp is not None:
            self.filtered += 0.07 * (zmp - self.filtered)
        self.zmp_goal = goal
        offset = axes @ np.clip(
            axes.T @ (goal + 0.08 * (goal - self.filtered) - mid),
            np.array([-0.085, -0.042]) * self.scale,
            np.array([0.085, 0.042]) * self.scale,
        )
        ff = d.qfrc_bias.copy()
        for i, share in enumerate([left, 1 - left]):
            point = np.array([*(centers[i] + offset), 0.0])
            mj.mj_jac(m, d, self.jac, None, point, self.feet[i])
            ff -= self.jac[2] * self.weight * share
        if self.manager and self.manager.ticks:
            q, dq = self.manager.q / self.ratio, self.manager.dq / self.ratio
        else:
            q, dq = self.plant.q, self.plant.dq
        return np.clip(
            ff[self.plant.vids] + self.kp * (qref - q) + self.kd * (vref - dq),
            -self.limit,
            self.limit,
        )
