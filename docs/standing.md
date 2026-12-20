# Finch 12 · Free-base standing

## Reproduce the trials

Run from an installed checkout. No display or CAN adapter is needed for the first three commands. Each output path is overwritten on repeat runs.

```sh
hpc stand --out runs/stand
hpc stand --backend virtual_can --out runs/can
hpc stand --backend virtual_can --push 20 --out runs/push

# macOS viewer
mjpython -m humanoid_pc stand --backend virtual_can --viewer
# Linux desktop
hpc stand --viewer
```

Finch starts upright with bent knees and both feet on the ground. After a 0.4 s hold, it extends its legs over two seconds while retaining a slight knee bend. The default trial lasts six seconds. Set `--seconds` to 5–30. The optional `--push` applies a force of −35 to 35 N along world X at the torso from 3.2 to 3.3 s. The default force is zero.

Open `stand.svg` for base height, center of mass (CoM) height, foot loads, pitch and support margin. `stand.csv` contains one row per 2 ms, including world-frame CoM coordinates and actual horizontal disturbance. `summary.json` records checks and summary values. A failed check returns a nonzero status. A fall or simulation fault aborts immediately. Use a fresh output directory for each trial.

## Model and controller

- [floating_xml()](../src/humanoid_pc/standing.py) derives the free-base model from Finch's existing MJCF. One free joint adds six unactuated velocities to twelve hinges. Gravity is 9.81 m/s². All robot geoms collide with the ground. Self-collision is disabled. No welds, support springs, mocap targets or base motors are present.
- Only initialization assigns the crouched pose. Joint torques then move the model. The controller computes a quintic rise and solves sagittal hip, knee and ankle targets using [analytical IK](../src/humanoid_pc/kinematics.py). Each leg has two 0.30 m links. FK returns ankle pivot x, z and foot pitch in the hip frame. IK selects the flexed-knee solution and rejects out-of-range poses.
- The IMU estimator integrates torso gyroscope readings. It corrects roll and pitch using acceleration when its magnitude is close to gravity. Yaw has no absolute reference. The controller uses the estimate at the start of each step. The report compares it to post-step MuJoCo orientation. Sensors are ideal, with no added noise or bias.
- The controller uses simulated CoM, foot poses, joint bias forces and Jacobians. It sets a fore-aft pressure target from CoM, pitch and pitch rate. Roll, roll rate and measured foot loads adjust the desired load split. Each foot's vertical force is mapped through its transposed point Jacobian. The actuated entries of bias minus these terms are added to joint PD tracking. Only hinge torques reach the simulator.
- `virtual_can` uses the same four virtual buses as v0.3. Calibration is performed before setting the crouch. The first control step reads the initialized pose, then joint feedback travels through MIT frames. Simulated legs use an **ideal 3:1 reduction** to respect the ±10 N·m motor encoding range. Motor position and speed are three times joint values. Joint torque is three times motor torque. Gear losses, backlash, temperature and electrical limits are not modeled. Arms are direct drive. The direct MuJoCo path has no gearbox and keeps the original joint torque caps.
- The 12 hinges rotate about local Y. Balance is limited to this double-support, flat-ground experiment. There is no independent hip or ankle roll actuation, stepping, walking or recovery from lying down. Sensor fusion does not estimate the complete floating-base state. No physical drives are commanded.

## Acceptance criteria

| Check | Requirement |
| --- | --- |
| Rise | Mean hip height in the final second exceeds the first sample by more than 12 cm |
| Foot loads | Both feet carry more than 5 N each from 0.2 s onward |
| Contacts | Only the soles touch the ground |
| Support margin | The projected center of mass stays inside the convex hull of active contacts from 0.2 s onward |
| Weight balance | Mean total load in the final second differs from model weight by less than 2% |
| Orientation | Absolute pitch and roll stay below 1° in the final second |
| Rest | Base translation speed stays below 0.02 m/s in the final second |

The support margin is the signed distance from projected CoM to the nearest supporting edge of the contact hull. It is a geometric diagnostic. Dynamic stability is checked separately by rolling the model forward and measuring the response. Tests verify zero base actuation, independent mass-weighted CoM, FK against MuJoCo, posture recovery and collapse with all torques off.

## Python API

```python
from humanoid_pc.kinematics import leg_fk, leg_ik
from humanoid_pc.standing import Stand

angles = leg_ik(-0.034, -0.45, 0.0)
print(leg_fk(*angles))

with Stand("virtual_can") as finch:
    for _ in range(3000):
        finch.step()
    print(finch.com, finch.forces(), finch.imu.pitch)
```

`Stand` owns the balancing policy. `Robot` and `hpc demo` continue to use the fixed-base joint tracker. To regenerate [the preview](stand.gif), install Pillow and run `python examples/render_stand.py` with OpenGL.
