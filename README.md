# humanoid-pc-controller

[简体中文](README.zh-CN.md) · [Configuration](docs/configuration.md) · [Contributing](CONTRIBUTING.md) · [MIT](LICENSE)

Run a 12-joint humanoid on your laptop. Send joint angles from Python, inspect the torques computed in C++17 and compare tracking in MuJoCo and a mock motor bank. No hardware, ROS or downloaded robot assets required.

![Finch moving its arms and legs on a fixed base in MuJoCo](docs/finch.gif)

**v0.2.0 · Single-joint CAN bench.** Try the DM4310 MIT driver on a virtual bus or inspect periodic feedback through Linux SocketCAN. Finch remains a fixed-base simulation with contacts disabled. Whole-body hardware control and balance remain out of scope.

## Run from a checkout

Use Python 3.11–3.13 with a C++17 compiler. On Ubuntu install `build-essential python3-dev python3-venv` for the matching interpreter. On macOS install Xcode Command Line Tools.

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -U pip
python -m pip install .
hpc doctor
hpc demo
hpc demo --backend mock --out runs/mock
```

## Hardware-free CAN check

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
