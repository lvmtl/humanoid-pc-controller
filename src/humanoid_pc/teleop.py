"""GLFW keyboard and mapped Xbox controllers. No window needed to test input."""

import time
from contextlib import contextmanager

import numpy as np

from .live import LIMIT, ZERO


def keyboard(keys):
    def pair(a, b):
        return int(a in keys) - int(b in keys)

    speed = 1 if "SHIFT" in keys else 0.55
    return LIMIT * speed * [pair("W", "S"), pair("A", "D"), pair("Q", "E")]


def xbox(axes):
    """GLFW standard layout. Positive stick X is right, positive Y is down."""
    raw = -np.asarray(axes, dtype=float)[[1, 0, 2]]
    return LIMIT * np.sign(raw) * np.clip((abs(raw) - 0.15) / 0.85, 0, 1)


def gamepad_input(state):
    """GLFW B stops, Start resets. A disconnected controller latches stop."""
    import glfw

    if state is None:
        return ZERO, True, False
    return (
        xbox(state.axes),
        bool(state.buttons[glfw.GAMEPAD_BUTTON_B]),
        bool(state.buttons[glfw.GAMEPAD_BUTTON_START]),
    )


def demo(t):
    if t < 3:
        return keyboard({"W", "SHIFT"}), False, False
    if t < 5:
        return keyboard({"W", "A"}), False, False
    if t < 6.95:
        return xbox((0, 1, -0.5)), False, False
    if t < 9.6:
        return keyboard({"W"}), t < 7.1, False
    if t < 10:
        return ZERO, False, True
    return (keyboard({"S", "SHIFT"}) if t < 12 else ZERO), False, False


@contextmanager
def desktop(sim, device):
    import glfw
    import mujoco as mj

    if not glfw.init():
        raise RuntimeError("GLFW display unavailable")
    context = None
    try:
        window = glfw.create_window(1000, 720, "Finch 18", None, None)
        if not window:
            raise RuntimeError("could not open GLFW window")
        glfw.make_context_current(window)
        glfw.swap_interval(0)
        glfw.set_input_mode(window, glfw.STICKY_KEYS, glfw.TRUE)
        context = mj.MjrContext(sim.m, mj.mjtFontScale.mjFONTSCALE_150)
        camera = mj.MjvCamera()
        camera.azimuth, camera.elevation, camera.distance = 135, -22, 2.8
        scene = mj.MjvScene(sim.m, maxgeom=500)
        option = mj.MjvOption()
        pad = None
        if device == "xbox":
            pad = next(
                (
                    j
                    for j in range(glfw.JOYSTICK_LAST + 1)
                    if glfw.joystick_is_gamepad(j)
                ),
                None,
            )
            if pad is None:
                raise RuntimeError("no GLFW mapped gamepad found")
        last = time.monotonic()

        def poll(mode):
            nonlocal last
            glfw.poll_events()
            keys = {
                k
                for k in (
                    "W",
                    "A",
                    "S",
                    "D",
                    "Q",
                    "E",
                    "SPACE",
                    "R",
                    "ESCAPE",
                    "LEFT_SHIFT",
                )
                if glfw.get_key(window, getattr(glfw, "KEY_" + k))
            }
            if glfw.window_should_close(window) or "ESCAPE" in keys:
                return None
            if "LEFT_SHIFT" in keys:
                keys.add("SHIFT")
            now = time.monotonic()
            # Only manual driving depends on an uninterrupted input stream.
            # A passive viewer can lose focus without losing planner updates.
            stop = "SPACE" in keys or (
                device in ("keyboard", "xbox")
                and (
                    not glfw.get_window_attrib(window, glfw.FOCUSED)
                    or now - last > 0.25
                )
            )
            last = now
            reset = "R" in keys
            v = keyboard(keys)
            if pad is not None:
                v, brake, resume = gamepad_input(glfw.get_gamepad_state(pad))
                stop = stop or brake
                reset = reset or resume
            camera.lookat[:] = [*sim.d.qpos[:2], 0.55]
            mj.mjv_updateScene(
                sim.m, sim.d, option, None, camera, mj.mjtCatBit.mjCAT_ALL, scene
            )
            viewport = mj.MjrRect(0, 0, *glfw.get_framebuffer_size(window))
            mj.mjr_render(viewport, scene, context)
            status = (
                "STOP LOCKED | neutral + R / Start"
                if sim.latched
                else mode + " | " + sim.phase
            )
            glfw.set_window_title(
                window, f"Finch 18 | {status} | Space / B stop | Esc exit"
            )
            glfw.swap_buffers(window)
            return v, stop, reset

        # Compile the rendering pipeline before arming the input watchdog.
        initial = poll("initializing")
        if initial is None:
            yield lambda mode: None
            return
        if initial[1]:
            sim.send(stop=True)
        last = time.monotonic()
        yield poll
    finally:
        if context is not None:
            context.free()
        glfw.terminate()
