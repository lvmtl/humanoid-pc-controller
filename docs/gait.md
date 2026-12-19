# Finch 18 · 迈步与平衡 / Balance and stepping

![Forward step with the orange left foot](step.gif)

## Reproduce the trials / 复现实验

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

默认结果目录为 `runs/gait_<mode>_<backend>`。每次运行会替换该目录的同名结果文件。用浏览器打开 `index.html` 即可离线回放，初始画面停在左脚离地最高点。橙色标识左脚，青色标识右脚，虚线表示载荷低于 1 N。页面中的足印忽略微小转角，验收计算保留足底转角。原始数据保存在 `gait.csv`，各项验收和虚拟总线统计保存在 `summary.json`。验收失败返回非零状态，失去地面支撑、跌倒或通信故障将中止运行。

## Model and controller

- [Gait](../src/humanoid_pc/gait.py) derives Finch 18 from the free-base Finch 12 MJCF. Each leg has hip yaw, roll and pitch, knee pitch and ankle pitch and roll. Each arm retains three joints. There are 18 hinge actuators plus six unactuated base velocities. The new axes share the original link inertia and mass. They do not add separate motor housings. Self-collision is disabled. All robot geoms can contact the level floor.
- The simulated base starts at 0.66 m in a bent-knee stance. Only initialization writes positions. The controller sends joint torques at a simulation interval of 2 ms. It never applies an external force to the torso. The fixed-base demos and `hpc stand` keep the Finch 12 model.
- The phase clock uses quintic interpolation with zero endpoint velocity and acceleration. The pelvis reference shifts laterally up to 96 mm. The swing foot rises up to 55 mm. Horizontal travel starts after lift begins and ends before descent completes. The forward trial sets a 140 mm foot displacement and a 70 mm pelvis advance. March reverses the weight transfer. Hold pauses the trajectory at its peak.
- The IK solution sets yaw to zero, rotates the leg plane by the hip roll angle, solves sagittal IK in that plane and cancels roll at the ankle. Torque tracking includes desired joint velocity. The controller also uses simulated CoM, foot frames, Jacobians, bias forces and an IMU tilt estimate. The timing schedule does not replan after unexpected terrain changes.
- On a flat horizontal plane the ZMP estimate uses the normal-force-weighted mean of active sole contact positions. Soft contact penetration is ignored in this approximation. The target is the projected CoM plus tilt and angular-rate corrections. The controller low-pass filters contact ZMP, adds 0.08 times the target-minus-filtered error, and clips the per-foot offset to ±85 mm fore-aft and ±42 mm laterally. The lateral schedule sets each leg's load share. Jacobian transposes map the planned ground forces into joint torque compensation. This is feedback with a prescribed load schedule, without a predictive optimizer.
- [Virtual CAN routes](../src/humanoid_pc/assets/finch18_can.yaml) assign 3, 6, 3 and 6 drives to four independent in-memory buses. The simulation assumes ideal reductions of 1:1 on arms, 3:1 on hip yaw and 4:1 on all other leg joints. The first command uses the initialized pose, then joint feedback comes from MIT frames. The experiment does not model gearbox losses, added motor mass, bus arbitration or physical timing.

## What counts as a step / 验收依据

1. 从有方向的足底盒体求最低点。连续离地计时要求整块摆动脚高于 10 mm、法向载荷低于 1 N，并且另一只脚承重超过模型重量的 90%。报告中的 liftoff_s 和 end_s 是满足该条件的最长连续区间边界。
2. 前迈和踏步的每次有效离地超过 0.6 s，悬停模式超过 2.4 s，最低点的峰值超过 40 mm。支撑脚在该区间内的中心漂移小于 4 mm，实测 ZMP 在局部足底矩形内，距边缘超过 5 mm。
3. 前迈时左脚在离地区间内前进超过 115 mm，最终脚位与目标的平面误差小于 10 mm。右脚全程保持接触且漂移小于 4 mm，基座前移超过 50 mm。原地踏步必须依次通过左右离地检查，重心先右移再左移，各超过 50 mm。
4. 全程只有脚底接地，躯干倾角小于 5°，基座高度超过 0.60 m。二维 ZMP 轨迹均方根距离小于 30 mm。最后一秒两脚各承重超过 25%，平均总承重与重量相差小于 2%，躯干倾角小于 1°，基座速度小于 0.025 m/s，平均重心横向偏差小于 10 mm。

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

Run `python -m pytest -q tests/test_gait.py` for the control and integration tests. Install Pillow with a working OpenGL context to regenerate the two GIFs via `python examples/render_gait.py`. The trials start from standing and end on two feet. Continuous forward walking, uneven terrain and real robot operation remain outside this release.
