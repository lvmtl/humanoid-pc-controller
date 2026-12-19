# Finch 18 · Continuous walking / 连续行走

![Virtual CAN rollout at four times simulation speed](walk.gif)

## Reproduce / 复现

```sh
hpc walk
hpc walk --backend virtual_can
hpc walk --distance 0.4 --length 0.08 --cadence 30 --lift 0.04 --out runs/short
```

The default trial uses 17,300 physics steps of 2 ms. Use `--viewer` for a following camera on Linux. On macOS run `mjpython -m humanoid_pc walk --backend virtual_can --viewer`. Without a viewer the simulation runs as fast as the host permits.

| Option | Default | Accepted input |
| --- | ---: | --- |
| `--distance` | 1 m | 0.3–2 m |
| `--length` | 0.10 m | 0.07–0.11 m nominal advancing step |
| `--cadence` | 24 | 18–30 alternating placements per minute |
| `--lift` | 0.045 m | 0.035–0.055 m peak planned clearance |

The input bounds define a simulation experiment. Run the checks on each combination. The commanded length is an upper bound on spacing between successive leading footprints. At cruise a trailing foot swings forward about twice that length. The planner divides the distance into N = ceil(distance / length) equal increments, halves the first and last increments and adds a closing placement. For 1 m with 10 cm increments the leading positions are 5, 15, …, 95, 100 cm, then both feet finish at 100 cm. The final closing placement counts only if the trailing foot lifts, advances and lands.

默认输出在 `runs/walk_mujoco` 或 `runs/walk_virtual_can`，重复运行覆盖同名文件。打开 `index.html` 可以播放和拖动时间轴。足印图随基座前移，忽略足底微小转角。CSV 使用世界坐标，保存全部 500 Hz 样本，回放取 50 Hz。JSON 提供实测步数、每步离地与落地时间、支撑脚漂移、ZMP 裕量和最终判定。

## Controller / 控制原理

The [planner](../src/humanoid_pc/walk.py) runs a linear inverted pendulum model independently in two horizontal axes. With constant CoM height 0.67 m, the estimated zero moment point is p = x − (0.67 / 9.81) x″. A discrete triple integrator updates position, velocity and acceleration under constant jerk at 100 Hz. The Riccati iteration minimizes squared ZMP error plus 10⁻⁵ times squared jerk. The preview term uses 200 future reference samples (2 s), holding the last reference beyond the end. This generates the nominal CoM path before rollout. The controller interpolates it at 500 Hz, applies Finch's pelvis offsets, solves leg IK and uses the existing measured contact ZMP and IMU feedback to adjust joint torques.

状态依次为准备、起步、巡航、减速、收步、静止。每步前 55% 转移载荷，后 45% 规划摆动。起步和减速通过改变步幅实现，步频保持不变。检测到摆动脚离地后，法向载荷恢复到 2 N 以上才允许进入下一周期，否则最多等待 0.5 秒。收步后用基座位置误差积分微调骨盆参考，限幅 ±25 mm，1.5 秒内回到双脚均衡承重，再保持站立 2.5 秒。整个过程只施加关节力矩，不重置基座或借助外部推力。

## Acceptance / 验收

- Distance uses the last two seconds' mean base X minus its initialized X of 0.034 m. Tolerance is 5 mm. Both feet must finish within 25 mm of their target X.
- The [independent report](../src/humanoid_pc/walk_report.py) requires alternating feet, sole clearance above 10 mm, swing load below 1 N and stance load above 90% of weight. Each counted swing must exceed 0.3 s and advance over 20 mm before reloading above 5 N. The stance foot must drift less than 5 mm during that interval, with at least 3 mm ZMP margin.
- No nonfoot contact is permitted. Peak tilt stays under 5°, 2D ZMP RMS tracking distance under 35 mm. The last two seconds require double support, peak tilt below 1°, peak base speed below 20 mm/s and fore-aft range below 3 mm. A failed check returns a nonzero exit code.
- No physical CAN link is opened. This uses Finch 18's [ideal gearing and flat-ground assumptions](gait.md). Timing and foot placement are preplanned. The controller has no obstacle avoidance, terrain adaptation or real-hardware validation.

```python
from humanoid_pc.walk import Walk
from humanoid_pc.standing import DT

with Walk("virtual_can", distance=1, length=.1, cadence=24, lift=.045) as robot:
    while robot.clock < round(robot.duration / DT):
        robot.step()
    print(robot.phase, robot.landed, robot.d.qpos[0] - .034)
```

Run `pytest -q tests/test_walk.py` for the preview, phase guard and both one-meter integration tests. Recreate the accelerated GIF with Pillow, OpenGL and `python examples/render_walk.py`.
