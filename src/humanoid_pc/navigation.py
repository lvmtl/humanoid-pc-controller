"""World XY goals and predictive yielding to moving MuJoCo cylinders."""

import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np

from .gait import walking_xml
from .live import LIMIT, PERIOD
from .omni import rotation

RADIUS = 0.40


@dataclass(frozen=True)
class Obstacle:
    x: float
    y: float
    vx: float
    vy: float
    radius: float = 0.065

    def __post_init__(self):
        if (
            not np.isfinite([self.x, self.y, self.vx, self.vy, self.radius]).all()
            or self.radius <= 0
        ):
            raise ValueError("invalid obstacle")

    def center(self, t):
        return np.array([self.x + t * self.vx, self.y + t * self.vy])

    def gap(self, xy, velocity, t, horizon):
        """Closest approach along a relative constant-velocity segment."""
        p = self.center(t) - xy
        v = np.array([self.vx, self.vy]) - velocity
        dt = np.clip(-(p @ v) / max(v @ v, 1e-12), 0, horizon)
        return np.linalg.norm(p + dt * v) - RADIUS - self.radius


def scene(goal, obstacles):
    root = ET.fromstring(walking_xml())
    world = root.find("worldbody")
    if goal is not None:
        ET.SubElement(
            world,
            "site",
            type="cylinder",
            size=".055 .003",
            pos=f"{goal[0]} {goal[1]} .002",
            rgba=".1 .9 .6 .8",
        )
    for i, o in enumerate(obstacles):
        body = ET.SubElement(
            world, "body", name=f"obstacle{i}", mocap="true", pos=f"{o.x} {o.y} .55"
        )
        ET.SubElement(
            body,
            "geom",
            type="cylinder",
            size=f"{o.radius} .55",
            rgba=".95 .25 .12 1",
            contype="0",
            conaffinity="1",
            mass="0",
        )
    return ET.tostring(root, encoding="unicode")


def navigate(anchor, goal, obstacles, t):
    """Track the goal in the body frame. Yield or escape a predicted conflict."""
    axes = rotation(anchor[2])
    error = goal - anchor[:2]
    desired = np.clip(axes.T @ error / PERIOD, -LIMIT[:2], LIMIT[:2])
    if np.linalg.norm(error) < 0.009:
        desired[:] = 0

    def clearance(v):
        return min(
            (o.gap(anchor[:2], axes @ v, t, 5.0) for o in obstacles), default=np.inf
        )

    if clearance(desired) > 0.045:
        return (*desired, 0.0), "track" if desired.any() else "arrived"
    if clearance(np.zeros(2)) > 0.02:
        return (0.0, 0.0, 0.0), "yield"
    options = [LIMIT[:2] * [x, y] for x in (-1, 0, 1) for y in (-1, 0, 1)]
    best = max(options, key=clearance)
    return (*best, 0.0), "evade"
