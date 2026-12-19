"""Recreate the accelerated README clip with Pillow and OpenGL."""

import mujoco as mj
from PIL import Image

from humanoid_pc.standing import DT
from humanoid_pc.walk import Walk


def main():
    cam = mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.lookat[:] = [0.54, 0, 0.65]
    cam.azimuth = 105
    cam.elevation = -10
    cam.distance = 2.05
    frames = []
    with Walk("virtual_can") as s, mj.Renderer(s.m, height=360, width=480) as renderer:
        for i in range(round(s.duration / DT)):
            s.step()
            if i % 100 == 0:
                renderer.update_scene(s.d, camera=cam)
                frames.append(Image.fromarray(renderer.render()).quantize(128))
    frames[0].save(
        "docs/walk.gif", save_all=True, append_images=frames[1:], duration=50, loop=0
    )


if __name__ == "__main__":
    main()
