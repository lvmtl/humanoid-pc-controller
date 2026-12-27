# Finch 12 · Multi-joint control

## Run and replay

After installation, run the commands from any writable directory. The optional example script uses a repository-relative path.

```sh
hpc doctor --backend virtual_can
hpc demo --backend virtual_can --seconds 6
hpc compare --seconds 6
python examples/finch_control.py --backend virtual_can
```

- `runs/virtual_can/trace.csv` and `tracking.svg` record the target and actual trajectory. The torque column contains the clipped request before wire quantization.
- `runs/virtual_can/can.json` reports calibration offsets, bus counts, saturation events and final drive state. Tx includes enable and disable, Rx counts validated control feedback. Initial calibration samples are excluded.
- `runs/compare/index.html` is a standalone replay. Select a joint, press play or scrub through the samples. `summary.json` separates backend disagreement from target tracking error. Use a fresh output directory to preserve older reports.
- For a live MuJoCo window use `hpc demo --backend virtual_can --viewer` on Linux or `mjpython -m humanoid_pc demo --backend virtual_can --viewer` on macOS.

In the replay, orange shows the target, blue shows direct MuJoCo control and green shows virtual CAN. When the measured traces overlap, use the lower chart to see their difference in milliradians. The page reads embedded data offline without connecting to motors. Use the 3D viewer to watch Finch move during a trial.

## Control cycle

1. Robot verifies all named targets and computes PD plus MuJoCo bias compensation in C++. Both paths use the same fixed-base physics model and the same controller. Bias and torso IMU come directly from the simulator.
2. The virtual path additionally clips to the DM4310 profile's ±10 N·m encoding range. Each axis sends a standard MIT torque command with zero drive-side gains. Commands are routed by bus and CAN ID, decoded, direction-corrected and applied together in one MuJoCo step.
3. Positions and speeds return as encoded feedback frames, in reverse order. The manager checks both IDs and status. Only complete batches become new joint snapshots. Quantization, calibration and clipping can produce different traces.
4. The optional State.imu contains local acceleration in m/s² and angular velocity in rad/s. The fixed torso reads approximately [0, 0, 9.81] and [0, 0, 0]. When a welded accelerometer reports zero on MuJoCo 3.10, the adapter projects the simulated body acceleration into the sensor frame. Mock and models without the two sensors return None.

## Routes and reference pose

| Bus | Joint group | Motor IDs | Feedback IDs |
| --- | --- | --- | --- |
| limb0 | left shoulder, elbow, wrist | 1–3 | 17–19 |
| limb1 | left hip, knee, ankle | 1–3 | 17–19 |
| limb2 | right shoulder, elbow, wrist | 1–3 | 17–19 |
| limb3 | right hip, knee, ankle | 1–3 | 17–19 |

Copy [the route file](../src/humanoid_pc/assets/finch_can.yaml) and use `Robot(backend="virtual_can", can_map="routes.yaml")` or `--can-map routes.yaml`. Provide one row for every joint. Command and feedback IDs must be unique within a bus. The same IDs can be reused on another bus. Names such as limb0 are in-memory labels only. No SocketCAN links are opened.

All 12 virtual motors start disabled. The calibrator collects 25 stationary frames per motor and takes the median. Set `encoder_bias` to simulate mounting offsets. The left and right sides use different directions. Joint angle equals `direction × (encoder position − zero)`. The model must start at rest with all joint angles at zero. Calibration runs for each new instance and applies only to the simulated drives.

## Fault handling

```python
from humanoid_pc import Robot
from humanoid_pc.demo import march

with Robot(backend="virtual_can") as robot:
    robot.step(march(robot.dt))
    robot.manager.inject("right_knee", "drop")
    try:
        robot.step(march(2 * robot.dt))
    except RuntimeError as error:
        print(error, robot.manager.diagnostics())
```

A missing frame (20 ms receive timeout), duplicate reply or fault status stops the entire group. Try `drop`, `duplicate` or `overcurrent`. On an incomplete batch the last complete snapshot remains available, torque commands are cleared and all endpoints disable. The internal simulator may have advanced one additional step. Create a new Robot after a latched fault. Invalid targets are rejected before sending. Use a context manager to stop the group on normal exit.

## Timing and limits

The synchronous API advances by 2 ms of simulated time per call. The [paced example](../examples/finch_control.py) runs a Python policy on a C++ worker with a monotonic clock, reports callback timing and counts missed deadlines. It blocks the calling thread. The policy must return a complete target mapping and must not concurrently modify the robot. Python callbacks, scheduling and queue operations can introduce jitter. There is no hard real-time guarantee or independent watchdog while the user pauses between steps.

Virtual buses omit arbitration, electrical faults and physical bit timing. This experiment tests frame handling and motion with a fixed torso. See [single-motor diagnostics](can.md) for Linux hardware access. For free-base trials, start with [standing](standing.md) or [walking](walking.md).
