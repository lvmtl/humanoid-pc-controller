"""Optional README preview. Requires Pillow and working OpenGL."""

import mujoco
from PIL import Image

from humanoid_pc import Robot
from humanoid_pc.demo import march

robot = Robot()
sim = robot.backend
frames = []
with mujoco.Renderer(sim.model, height=480, width=480) as renderer:
    for i in range(1, 2001):
        robot.step(march(i * robot.dt))
        if i > 1000 and i % 25 == 0:
            renderer.update_scene(sim.data, camera="front")
            frames.append(Image.fromarray(renderer.render()).quantize(128))
frames[0].save(
    "docs/finch.gif", save_all=True, append_images=frames[1:], duration=50, loop=0
)
