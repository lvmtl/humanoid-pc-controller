"""Model registry and validation for the Finch-compatible biped controller."""

import hashlib
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml

from .gait import walking_xml
from .robot import UniqueLoader

ASSETS = Path(__file__).with_name("assets")
REGISTRY = {
    "finch": ASSETS / "finch_biped.yaml",
    "sparrow": ASSETS / "sparrow_biped.yaml",
}


@dataclass(frozen=True)
class Adapter:
    name: str
    xml: str
    scale: float
    mass: float
    effort: float

    def metadata(self):
        return {
            "model": self.name,
            "model_sha256": hashlib.sha256(self.xml.encode()).hexdigest(),
            "length_scale": self.scale,
            "mass_kg": self.mass,
            "effort_scale": self.effort,
            "actuated_dof": 18,
        }


def load_adapter(model):
    """Load a registered model or a YAML descriptor next to its self-contained MJCF."""
    path = REGISTRY.get(str(model), Path(model))
    data = yaml.load(path.read_text(), Loader=UniqueLoader)
    if not isinstance(data, dict) or set(data) != {"name", "mjcf", "scale", "aliases"}:
        raise ValueError("expected name, mjcf, scale and aliases")
    scale = float(data["scale"])
    if not 0.8 <= scale <= 1.05:
        raise ValueError("supported length scale is 0.8 to 1.05")
    root = ET.parse(path.parent / data["mjcf"]).getroot()
    aliases = data["aliases"]
    if not isinstance(aliases, dict) or len(set(aliases.values())) != len(aliases):
        raise ValueError(
            "aliases must be a one-to-one mapping of source names to canonical roles"
        )
    known = {e.get("name") for e in root.iter() if e.get("name")}
    if not set(aliases) <= known:
        raise ValueError("alias source not found")
    for e in root.iter():
        for attr in ("name", "joint", "body", "site", "geom", "target"):
            if e.get(attr) in aliases:
                e.set(attr, aliases[e.get(attr)])
    reference = mj.MjModel.from_xml_string(walking_xml())
    # The tracker uses canonical actuator order, independent of the source order.
    names = [reference.actuator(i).name for i in range(reference.nu)]
    actuator = root.find("actuator")
    if actuator is None or len(actuator) != len(names):
        raise ValueError("expected exactly 18 actuators")
    by_name = {e.get("name"): e for e in actuator}
    if set(by_name) != set(names):
        raise ValueError("actuator role mapping mismatch")
    actuator[:] = [by_name[n] for n in names]
    xml = ET.tostring(root, encoding="unicode")
    m = mj.MjModel.from_xml_string(xml)
    if (m.nq, m.nv, m.nu, m.njnt) != (25, 24, 18, 19):
        raise ValueError("expected one free root and eighteen hinges")
    if (
        m.joint("base").type[0] != mj.mjtJoint.mjJNT_FREE
        or m.joint("base").qposadr[0] != 0
    ):
        raise ValueError("base must be the first free joint")
    if not np.isclose(m.opt.timestep, 0.002) or not np.allclose(
        m.opt.gravity, [0, 0, -9.81]
    ):
        raise ValueError("expected 2 ms timestep and Earth gravity")
    for n in names:
        j, r, a = m.joint(n), reference.joint(n), m.actuator(n)
        if (
            j.type[0] != mj.mjtJoint.mjJNT_HINGE
            or not j.limited[0]
            or not np.allclose(j.axis, r.axis)
            or not np.allclose(j.range, r.range)
            or a.trnid[0] != j.id
            or a.trntype[0] != mj.mjtTrn.mjTRN_JOINT
            or not np.allclose(a.gear, [1, 0, 0, 0, 0, 0])
            or a.gaintype[0] != mj.mjtGain.mjGAIN_FIXED
            or a.gainprm[0] != 1
            or a.biastype[0] != mj.mjtBias.mjBIAS_NONE
            or a.dyntype[0] != mj.mjtDyn.mjDYN_NONE
            or a.ctrllimited[0]
            or a.forcelimited[0]
        ):
            raise ValueError(f"incompatible hinge or torque motor: {n}")
        body, ref_body = m.body(j.bodyid[0]), reference.body(r.bodyid[0])
        if (
            not np.allclose(body.pos, ref_body.pos * scale, atol=1e-6)
            or not np.allclose(body.quat, ref_body.quat)
            or m.body(body.parentid[0]).name
            != reference.body(ref_body.parentid[0]).name
        ):
            raise ValueError(f"incompatible link geometry: {n}")
    for side in ("left", "right"):
        name = side + "_sole"
        g, r = m.geom(name), reference.geom(name)
        if (
            g.type[0] != mj.mjtGeom.mjGEOM_BOX
            or not np.allclose(g.size, r.size * scale)
            or not np.allclose(g.pos, r.pos * scale)
            or not np.allclose(g.quat, r.quat)
        ):
            raise ValueError(f"incompatible sole: {name}")
        site, ref_site = m.site(side + "_center"), reference.site(side + "_center")
        if not np.allclose(site.pos, ref_site.pos * scale):
            raise ValueError("incompatible sole center")
    for name in ("torso_acc", "torso_gyro"):
        sensor = m.sensor(name)
        if sensor.dim[0] != 3 or sensor.type[0] != reference.sensor(name).type[0]:
            raise ValueError(f"incompatible IMU sensor: {name}")
    mass = float(m.body_mass.sum())
    effort = mass / reference.body_mass.sum() * scale
    if not 0.3 <= effort <= 1.1:
        raise ValueError("model mass exceeds the validated torque envelope")
    return Adapter(data["name"], xml, scale, mass, float(effort))
