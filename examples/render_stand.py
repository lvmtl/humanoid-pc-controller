"""Render the actual free-base virtual CAN rollout with Pillow and OpenGL."""

import mujoco
from PIL import Image

from humanoid_pc.standing import Stand

frames = []
with Stand("virtual_can") as s, mujoco.Renderer(s.m, height=480, width=480) as renderer:
    for i in range(1601):
        if i % 25 == 0:
            renderer.update_scene(s.d, camera="front")
            frames.append(Image.fromarray(renderer.render()).quantize(128))
        s.step()
frames[0].save(
    "docs/stand.gif", save_all=True, append_images=frames[1:], duration=50, loop=0
)
