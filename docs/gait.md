# Finch 18 · Balance and stepping

![Forward step with the orange left foot](step.gif)

## Reproduce the trials

Use the project installation instructions first. These commands need no display, hardware or kernel CAN modules.

| Command | Duration | Experiment |
| --- | ---: | --- |
| `hpc gait --mode step` | 6.5 s | Shift right, advance the left foot 14 cm, regain double support |
| `hpc gait --mode hold` | 8.5 s | Lift the left foot, dwell at the apex for 2 s, lower it |
| `hpc gait --mode march` | 10.5 s | One alternating left/right cycle, returning to the original stance |

Use `--backend virtual_can` to route the same controller through all 18 simulated motors. The default backend is `mujoco`. Add `--viewer` on a Linux desktop. On macOS run `mjpython -m humanoid_pc gait --backend virtual_can --viewer`.

```sh
hpc gait --mode step --backend virtual_can --out runs/first
hpc gait --mode hold --backend virtual_can --out runs/balance
hpc gait --mode march --backend virtual_can --out runs/march
```

Results go to `runs/gait_<mode>_<backend>` by default. Repeating a run replaces files with the same names. Open `index.html` offline to see the left foot at peak clearance. Orange marks the left foot and teal marks the right. A dashed outline indicates a load below 1 N. The view omits small foot rotations, while the evaluator uses the oriented sole. Inspect `gait.csv` for raw samples and `summary.json` for checks and virtual bus statistics. A failed check returns a nonzero exit code. Loss of support, a fall or a communication fault aborts the trial.

## Model and controller

- [Gait](../src/humanoid_pc/gait.py) derives Finch 18 from the free-base Finch 12 MJCF. Each leg has hip yaw, roll and pitch, knee pitch and ankle pitch and roll. Each arm retains three joints. There are 18 hinge actuators plus six unactuated base velocities. The new axes share the original link inertia and mass. They do not add separate motor housings. Self-collision is disabled. All robot geoms can contact the level floor.
- The simulated base starts at 0.66 m in a bent-knee stance. Only initialization writes positions. The controller sends joint torques at a simulation interval of 2 ms. It never applies an external force to the torso. The fixed-base demos and `hpc stand` keep the Finch 12 model.
- The phase clock uses quintic interpolation with zero endpoint velocity and acceleration. The pelvis reference shifts laterally up to 96 mm. The swing foot rises up to 55 mm. Horizontal travel starts after lift begins and ends before descent completes. The forward trial sets a 140 mm foot displacement and a 70 mm pelvis advance. March reverses the weight transfer. Hold pauses the trajectory at its peak.
- The IK solution sets yaw to zero, rotates the leg plane by the hip roll angle, solves sagittal IK in that plane and cancels roll at the ankle. Torque tracking includes desired joint velocity. The controller also uses simulated CoM, foot frames, Jacobians, bias forces and an IMU tilt estimate. The timing schedule does not replan after unexpected terrain changes.
- On a flat horizontal plane the ZMP estimate uses the normal-force-weighted mean of active sole contact positions. Soft contact penetration is ignored in this approximation. The target is the projected CoM plus tilt and angular-rate corrections. The controller low-pass filters contact ZMP, adds 0.08 times the target-minus-filtered error, and clips the per-foot offset to ±85 mm fore-aft and ±42 mm laterally. The lateral schedule sets each leg's load share. Jacobian transposes map the planned ground forces into joint torque compensation. This is feedback with a prescribed load schedule, without a predictive optimizer.
- [Virtual CAN routes](../src/humanoid_pc/assets/finch18_can.yaml) assign 3, 6, 3 and 6 drives to four independent in-memory buses. The simulation assumes ideal reductions of 1:1 on arms, 3:1 on hip yaw and 4:1 on all other leg joints. The first command uses the initialized pose, then joint feedback comes from MIT frames. The experiment does not model gearbox losses, added motor mass, bus arbitration or physical timing.

## What counts as a step

1. Clearance uses the lowest corner of the rotated sole box. A swing counts while the entire foot is above 10 mm, its load is below 1 N and the opposite foot carries over 90% of body weight. The report records the longest continuous interval as `liftoff_s` and `end_s`.
2. Each swing must last over 0.6 s for stepping and marching, or over 2.4 s for a hold. Peak clearance must exceed 40 mm. The stance foot center must drift less than 4 mm and the measured zero moment point (ZMP) must stay more than 5 mm inside the stance sole.
3. In a forward step the left foot must advance over 115 mm during swing and finish within 10 mm of its planar target. The right foot must remain in contact with less than 4 mm drift. The base must advance over 50 mm. Marching requires left then right swings and center of mass shifts over 50 mm to the right and then the left.
4. Only the soles may contact the floor. Torso tilt must stay below 5°, base height above 0.60 m and planar ZMP RMS error below 30 mm. During the final second, each foot must carry over 25% of body weight, mean total load must be within 2% of body weight, tilt below 1°, base speed below 0.025 m/s and mean lateral center of mass offset below 10 mm.

![One in-place marching cycle](march.gif)

## Python

```python
from humanoid_pc.gait import Gait
from humanoid_pc.standing import DT

with Gait(mode="step", backend="virtual_can") as trial:
    for _ in range(round(trial.duration / DT)):
        trial.step()
    loads, zmp, other = trial.contacts()
    print(trial.com, loads, zmp, other)
```

Run `python -m pytest -q tests/test_gait.py` for the control and integration tests. Install Pillow with a working OpenGL context to regenerate the two GIFs via `python examples/render_gait.py`. The trials start from standing and end on two feet. For continuous forward walking, see [the walking controller](walking.md). These trials assume a flat simulated floor.
