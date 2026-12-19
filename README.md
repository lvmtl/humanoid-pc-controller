# humanoid-pc-controller

[简体中文](README.zh-CN.md) · [Configuration](docs/configuration.md) · [Contributing](CONTRIBUTING.md) · [MIT](LICENSE)

Run a 12-joint humanoid on your laptop. Send joint angles from Python, inspect the torques computed in C++17 and compare tracking in MuJoCo and a mock motor bank. No hardware, ROS or downloaded robot assets required.

![Finch rises from a crouch on two feet in MuJoCo](docs/stand.gif)

**v0.4.0 · Free-base standing.** Finch rises from a two-foot crouch under gravity with an unactuated floating base. Run the same balance policy directly in MuJoCo or through twelve virtual CAN drives. See [the experiment and acceptance criteria](docs/standing.md).

## Run from a checkout

Use Python 3.11–3.13 with a C++17 compiler. On Ubuntu install `build-essential python3-dev python3-venv` for the matching interpreter. On macOS install Xcode Command Line Tools.

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -U pip
python -m pip install .
hpc stand
hpc stand --backend virtual_can --push 20 --out runs/push
hpc demo --backend mock --out runs/mock
```

Open `runs/push/stand.svg` to inspect the response. Use `mjpython -m humanoid_pc stand --viewer --backend virtual_can` on macOS or `hpc stand --viewer` on a Linux desktop. The earlier fixed-base demo remains available below.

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
