# Finch 12 · 双脚起身 / Free-base standing

## 可复现实验 / Trials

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

实验从双脚落地、屈膝、躯干直立的姿势开始。前 0.4 秒保持姿势，随后用 2 秒伸腿，膝关节保留少量弯曲。默认总时长 6 秒，可用 `--seconds` 选择 5 至 30 秒。可选 `--push` 在 3.2 到 3.3 秒间对躯干施加沿世界 X 轴的力，范围为 −35 至 35 N。默认没有外加推力。

Open `stand.svg` for base height, center of mass (CoM) height, foot loads, pitch and support margin. `stand.csv` contains one row per 2 ms, including world-frame CoM coordinates and actual horizontal disturbance. `summary.json` records checks and summary values. A failed check returns a nonzero status. A fall or simulation fault aborts immediately. Use a fresh output directory for each trial.

## Model and controller

- [floating_xml()](../src/humanoid_pc/standing.py) derives the free-base model from Finch's existing MJCF. One free joint adds six unactuated velocities to twelve hinges. Gravity is 9.81 m/s². All robot geoms collide with the ground. Self-collision is disabled. No welds, support springs, mocap targets or base motors are present.
- Only initialization assigns the crouched pose. Joint torques then move the model. The controller computes a quintic rise and solves sagittal hip, knee and ankle targets using [analytical IK](../src/humanoid_pc/kinematics.py). Each leg has two 0.30 m links. FK returns ankle pivot x, z and foot pitch in the hip frame. IK selects the flexed-knee solution and rejects out-of-range poses.
- The IMU estimator integrates torso gyroscope readings. It corrects roll and pitch using acceleration when its magnitude is close to gravity. Yaw has no absolute reference. The controller uses the estimate at the start of each step. The report compares it to post-step MuJoCo orientation. Sensors are ideal, with no added noise or bias.
- The controller uses simulated CoM, foot poses, joint bias forces and Jacobians. It sets a fore-aft pressure target from CoM, pitch and pitch rate. Roll, roll rate and measured foot loads adjust the desired load split. Each foot's vertical force is mapped through its transposed point Jacobian. The actuated entries of bias minus these terms are added to joint PD tracking. Only hinge torques reach the simulator.
- `virtual_can` uses the same four virtual buses as v0.3. Calibration is performed before setting the crouch. The first control step reads the initialized pose, then joint feedback travels through MIT frames. Simulated legs use an **ideal 3:1 reduction** to respect the ±10 N·m motor encoding range. Motor position and speed are three times joint values. Joint torque is three times motor torque. Gear losses, backlash, temperature and electrical limits are not modeled. Arms are direct drive. The direct MuJoCo path has no gearbox and keeps the original joint torque caps.
- The 12 hinges rotate about local Y. Balance is limited to this double-support, flat-ground experiment. There is no independent hip or ankle roll actuation, stepping, walking or recovery from lying down. Sensor fusion does not estimate the complete floating-base state. No physical drives are commanded.

## 验收条件 / Acceptance criteria

| 检查 | 判定条件 |
| --- | --- |
| 起身高度 | 最后一秒平均髋部高度比首个采样点高 12 cm 以上 |
| 双脚承重 | 0.2 s 起每只脚法向接触力均大于 5 N |
| 无额外支撑 | 全程没有足底之外的部位接触地面 |
| 支撑裕量 | 0.2 s 起重心投影始终在有效接触点凸包内 |
| 重力平衡 | 最后一秒双脚平均总承重与模型重量偏差小于 2% |
| 姿态 | 最后一秒俯仰、横滚绝对值均小于 1° |
| 静止 | 最后一秒基座平移速度始终小于 0.02 m/s |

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
