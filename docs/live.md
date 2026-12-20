# Finch 18 · Live control and navigation

[Quick start](../README.md#quick-start) · [Online gait](../src/humanoid_pc/live.py) · [Input mapping](../src/humanoid_pc/teleop.py) · [Navigation](../src/humanoid_pc/navigation.py) · [Tests](../tests/test_live.py)

Use a regular Python terminal on macOS or Linux after [installation](../README.md#quick-start). The live viewer runs its own GLFW loop on the main thread. Only the simulated Finch plant is available, including when using virtual CAN.

## Drive the robot

```sh
hpc teleop --input keyboard --timeout 180
hpc teleop --input xbox --backend virtual_can --timeout 180
```

| Action | Keyboard | Xbox / GLFW standard mapping |
| --- | --- | --- |
| Forward / reverse | W / S | Left stick up / down |
| Left / right | A / D | Left stick left / right |
| Turn left / right | Q / E | Right stick left / right |
| Speed | Hold left Shift for full speed, otherwise 55% | Proportional above 15% dead zone |
| Normal stop | Release directions | Center sticks |
| Latch stop | Space | B |
| Reset after double support | Neutral + R | Neutral + Start |
| Close simulation | Esc | Esc on keyboard |

Keep the window focused. Hold a direction through load transfer (about 1.5 s) to initiate a step. Short taps can end before liftoff. The controller samples commands every 20 ms. The newest velocity sets the next swing target. An ordinary release allows the current swing to finish and the trailing foot to close. Each cycle takes about 2.4 s, up to 70 mm forward, 14 mm lateral and 0.09 rad rotation. These are nominal motion limits. The desktop loop is paced by wall time and can run slower under load.

Space or B cancels further horizontal swing commands, lowers an airborne foot over 0.45 s and transfers load back to double support. Balance torque remains active. The lock rejects movement until reset. Loss of manual window focus, a disconnected controller or a manual input interruption over 250 ms also latches stop. Reconnect the mapped controller at its original GLFW index or restart the session. This simulation stop has no physical power cutoff. Closing the window exits the simulation.

## Headless trials

```sh
hpc teleop --input demo --out runs/remote
hpc navigate --goal 0.60 0.04 --obstacle 0.62 -1 0 0.10 0.065 --out runs/crossing
python -m pytest -q tests/test_live.py
```

Add `--viewer` for a paced 3D demonstration or `--backend virtual_can` to route the 18 joint commands through virtual drives. The demo injects keyboard and stick values, reverses direction, issues a mid-swing stop, attempts movement while locked, then resets from neutral and walks back. Tests also inject a controller disconnect and a stale command. No physical gamepad or robot is required for the tests.

Open the output directory's `index.html` to replay the recorded motion. The blue arrow follows the physical base. The teal track averages the two measured ankle positions after removing the lateral hip offsets. The grid spacing is 10 cm. `trace.csv` records phase, lock, commanded body velocity and measured motion at 50 Hz. `summary.json` reports completion and clearance. Use independent output directories to keep trials.

## Follow a target around moving traffic

`--goal X Y` uses world coordinates in meters relative to the initial stance center. Each repeatable `--obstacle X Y VX VY R` creates a collidable vertical cylinder with initial center (m), constant world velocity (m/s) and radius (m). The green disk marks the goal. The controller uses known simulated obstacle motion and measured foot poses. No camera or lidar perception is involved.

The local planner predicts closest approach over five seconds. It yields if staying put provides clearance, otherwise it samples nine escape velocities. It retries the goal as the path clears. It cannot guarantee passage through a static blockage or avoid every incoming object. A blocked goal times out. Use `--timeout` to set the simulation deadline in seconds (default 60, maximum 600).

Success requires less than 20 mm final position error, a full second of settled double support, peak tilt under 5°, no collision and positive clearance outside the 0.40 m base disk. Collision or loss of support aborts the run. The walker uses contact-gated joint torques at 500 Hz on flat ground. Its local feedback uses measured feet and smooth load transfers. The separate [omni command](omni.md) retains preview for known routes.

### Measured crossing trial

The crossing command above produced the following local results with Python 3.13 and MuJoCo 4.2.0. Clearance is measured from the edge of the base disk to the cylinder surface.

| Measurement | Direct MuJoCo | Virtual CAN |
| --- | ---: | ---: |
| Steps | 11 | 11 |
| Final error | 3.57 mm | 3.67 mm |
| Minimum margin | 30.09 mm | 30.27 mm |
| Peak tilt | 0.79° | 0.80° |
| Simulation time | 33.68 s | 33.66 s |
