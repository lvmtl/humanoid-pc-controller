"""Render a virtual CAN step with MuJoCo and Pillow, from the repository root."""

import mujoco
from PIL import Image

from humanoid_pc.gait import Gait
from humanoid_pc.standing import DT


def render(mode):
    frames = []
    with (
        Gait(mode, "virtual_can") as s,
        mujoco.Renderer(s.m, height=420, width=480) as renderer,
    ):
        for i in range(round(s.duration / DT)):
            s.step()
            if i % 25 == 0:
                renderer.update_scene(s.d, camera="front")
                frames.append(Image.fromarray(renderer.render()).quantize(128))
    frames[0].save(
        f"docs/{mode}.gif", save_all=True, append_images=frames[1:], duration=50, loop=0
    )


if __name__ == "__main__":
    render("step")
    render("march")
