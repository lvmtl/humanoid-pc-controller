# humanoid-pc-controller

[简体中文](README.zh-CN.md) · [Configuration](docs/configuration.md) · [Contributing](CONTRIBUTING.md) · [MIT](LICENSE)

Run Finch 18 gait trials and Finch 12 joint-control experiments on a laptop. No hardware, ROS or downloaded robot assets required.

![Finch 18 walking one meter at 4x speed](docs/walk.gif)

**v0.6.0 · Continuous walking.** Finch 18 takes twelve alternating steps over one meter and stops in double support. Tune length, cadence and clearance. See [LIPM, ZMP preview and acceptance checks](docs/walking.md).

## Run from a checkout

Use Python 3.11–3.13 with a C++17 compiler. On Ubuntu install `build-essential python3-dev python3-venv` for the matching interpreter. On macOS install Xcode Command Line Tools.

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -U pip
python -m pip install .
hpc walk --backend virtual_can
```

Open `runs/walk_virtual_can/index.html` for offline replay. On macOS run `mjpython -m humanoid_pc walk --backend virtual_can --viewer`. On Linux use `hpc walk --viewer`.

## Single steps and marching

```sh
hpc gait --mode step --backend virtual_can
hpc gait --mode hold
hpc gait --mode march
```

Open `runs/gait_step_virtual_can/index.html` for an offline replay of foot loads, clearance, center of mass and zero moment point (ZMP). On macOS use `mjpython -m humanoid_pc gait --backend virtual_can --viewer` for 3D. On a Linux desktop use `hpc gait --viewer`.

`hpc stand` keeps the [Finch 12 squat-to-stand test](docs/standing.md). Use `hpc demo` for the original fixed-base tracker.

## 12-joint virtual CAN

```sh
hpc doctor --backend virtual_can
hpc demo --backend virtual_can
hpc compare
```

Open `runs/compare/index.html` in your browser to replay each joint. See [multi-joint control](docs/virtual-can.md) for routing, calibration, faults, the viewer and pacing. Switch the example below to `backend="mujoco"` to bypass CAN.

```python
from humanoid_pc import Robot
from humanoid_pc.demo import march

with Robot(backend="virtual_can") as robot:
    for i in range(1, 1001):
        state = robot.step(march(i * robot.dt))
    print(state.position["left_knee"], state.imu)
```

## Single-motor bench

```sh
hpc can demo
hpc can doctor
hpc can calibrate --out runs/elbow.json
hpc can doctor --calibration runs/elbow.json
```

These commands use an in-process emulator. Choose a new path for each calibration. See the [CAN bench guide](docs/can.md) for vcan, passive diagnostics and limits.

## MuJoCo results

The default `hpc demo` run advances 3,000 fixed steps in six simulated seconds. Open `runs/finch/tracking.svg` in a browser to compare target and measured positions. Each panel uses its own vertical scale. `trace.csv` records time and each joint's target, position, velocity and commanded torque. Reusing an output directory replaces these two files.

For a live window on a desktop with OpenGL use one of the following.

```sh
# Linux
hpc demo --viewer --seconds 20
# macOS
mjpython -m humanoid_pc demo --viewer --seconds 20
```

A headless run needs no display. If the viewer fails, run without `--viewer` to check physics and reports separately.

## Python

```python
from humanoid_pc import Robot

robot = Robot(backend="mujoco")  # or "mock"
goal = robot.get_state().position
for tick in range(500):
    goal["left_elbow"] = -0.6 * (tick + 1) / 500
    state = robot.step(goal)
print(state.time, state.position["left_elbow"])
```

Each step consumes a complete mapping in radians and returns an independent snapshot. Use `Robot(config="path/to/robot.yaml")` for another compatible model. See [the configuration contract](docs/configuration.md) for limits, units and faults.

## Development

See [development and tests](CONTRIBUTING.md) and [release notes](CHANGELOG.md). The bench is separate from Robot. Physical motion has not been validated.
