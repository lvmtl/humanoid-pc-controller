"""Build renderable triangles in local MuJoCo geometry coordinates."""

from functools import lru_cache
from itertools import product

import mujoco as mj
import numpy as np


@lru_cache
def primitive(kind, size):
    if kind == mj.mjtGeom.mjGEOM_BOX:
        points = np.array(list(product((-1, 1), repeat=3))) * size
        faces = []
        for axis in (1, 2, 4):
            other = [n for n in (1, 2, 4) if n != axis]
            for base in (0, axis):
                a, b = (base + n for n in other)
                faces.extend([[base, a, a + b - base], [base, a + b - base, b]])
        return points, faces
    radius, half, _ = size
    if kind == mj.mjtGeom.mjGEOM_CYLINDER:
        rings = [(0, -half), (radius, -half), (radius, half), (0, half)]
    elif kind in (
        mj.mjtGeom.mjGEOM_CAPSULE,
        mj.mjtGeom.mjGEOM_SPHERE,
        mj.mjtGeom.mjGEOM_ELLIPSOID,
    ):
        height = half if kind == mj.mjtGeom.mjGEOM_CAPSULE else 0
        rings = [
            (radius * np.cos(a), radius * np.sin(a) + np.sign(a) * height)
            for a in np.linspace(-np.pi / 2, np.pi / 2, 10)
        ]
    else:
        raise ValueError(f"Unsupported studio geometry {kind}")
    points = np.array(
        [
            [r * np.cos(a), r * np.sin(a), z]
            for r, z in rings
            for a in np.arange(16) * np.pi / 8
        ]
    )
    if kind == mj.mjtGeom.mjGEOM_ELLIPSOID:
        points *= np.array(size) / radius
    faces = []
    for i in range(len(rings) - 1):
        for j in range(16):
            a, b = i * 16 + j, i * 16 + (j + 1) % 16
            faces.extend([[a, b, a + 16], [b, b + 16, a + 16]])
    return points, faces


def display_mesh(points, faces):
    """Cluster vertices for large display meshes only. Physics keeps the original asset."""
    if len(faces) <= 1500:
        return points, faces
    span = np.ptp(points, axis=0).max()
    if not span:
        return points, faces
    for divisions in (24, 16, 10, 6):
        cells = np.floor((points - points.min(axis=0)) * divisions / span).astype(int)
        _, inverse = np.unique(cells, axis=0, return_inverse=True)
        inverse = inverse.reshape(-1)
        counts = np.bincount(inverse)
        vertices = np.column_stack(
            [np.bincount(inverse, weights=axis) / counts for axis in points.T]
        )
        triangles = inverse[faces]
        triangles = triangles[
            (triangles[:, 0] != triangles[:, 1])
            & (triangles[:, 1] != triangles[:, 2])
            & (triangles[:, 2] != triangles[:, 0])
        ]
        _, keep = np.unique(np.sort(triangles, axis=1), axis=0, return_index=True)
        if len(keep) and len(keep) <= 1500:
            return vertices, triangles[keep]
    return points, faces


def geometry(robot):
    model = robot.model
    shapes = []
    for geom in range(model.ngeom):
        if model.geom_bodyid[geom] == 0 or model.geom_rgba[geom, 3] == 0:
            continue
        kind = model.geom_type[geom]
        if kind == mj.mjtGeom.mjGEOM_MESH:
            mesh = model.geom_dataid[geom]
            first = model.mesh_vertadr[mesh]
            points = model.mesh_vert[first : first + model.mesh_vertnum[mesh]]
            first = model.mesh_faceadr[mesh]
            faces = model.mesh_face[first : first + model.mesh_facenum[mesh]]
            points, faces = display_mesh(points, faces)
            faces = faces.tolist()
        else:
            points, faces = primitive(int(kind), tuple(model.geom_size[geom]))
        shapes.append(
            {
                "id": geom,
                "points": points.round(6).tolist(),
                "faces": faces,
                "foot": robot.foot_ids.index(model.geom_bodyid[geom])
                if model.geom_bodyid[geom] in robot.foot_ids
                else -1,
            }
        )
    if not shapes:
        raise ValueError("The model has no visible geometry")
    return shapes


def overlays(robot, shapes):
    m, d = robot.model, robot.data
    com = d.subtree_com[1]
    jac = np.empty((3, m.nv))
    mj.mj_jacSubtreeCom(m, d, jac, 1)
    velocity = jac @ d.qvel
    capture = com[:2] + velocity[:2] * np.sqrt(max(com[2], 0) / 9.81)
    contacts = []
    for i, contact in enumerate(d.contact):
        if robot.floor not in contact.geom:
            continue
        body = m.geom_bodyid[
            contact.geom[1] if contact.geom[0] == robot.floor else contact.geom[0]
        ]
        if body in robot.foot_ids:
            force = np.empty(6)
            mj.mj_contactForce(m, d, i, force)
            if force[0] > 0:
                contacts.append([*contact.pos[:2], float(force[0])])
    transforms = [
        np.r_[d.geom_xpos[g["id"]], d.geom_xmat[g["id"]]].round(6).tolist()
        for g in shapes
    ]
    return {
        "com": com.tolist(),
        "capture": capture.tolist(),
        "contacts": contacts,
        "transforms": transforms,
    }
