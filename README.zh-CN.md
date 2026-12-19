# humanoid-pc-controller 中文指南

[English](README.md) · [配置规范](docs/configuration.md) · [贡献指南](CONTRIBUTING.md)

在电脑上运行 Finch 18 步态实验和 Finch 12 关节控制实验，无需实机、ROS 或额外下载模型。

![Finch 18 连续行走一米，四倍速播放](docs/walk.gif)

**v0.6.0 · 连续行走** 默认交替迈出 12 步，前进 1 米后收步站稳。支持可调步长、步频和抬脚高度。见 [线性倒立摆、ZMP 预瞄控制与验收说明](docs/walking.md)。

## 快速开始

建议使用 Python 3.11–3.13。macOS 需要 Xcode 命令行工具，Ubuntu 需要 C++17 编译器、对应的 Python 开发头文件和 venv。进入仓库目录执行以下命令。

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -U pip
python -m pip install .
hpc walk --backend virtual_can
```

打开 `runs/walk_virtual_can/index.html` 回放。macOS 三维窗口使用 `mjpython -m humanoid_pc walk --backend virtual_can --viewer`，Linux 使用 `hpc walk --viewer`。

## 单步与原地踏步

```sh
hpc gait --mode step --backend virtual_can
hpc gait --mode hold
hpc gait --mode march
```

打开 `runs/gait_step_virtual_can/index.html` 回放第一步，观察足底载荷、离地高度、重心和零力矩点（ZMP）。macOS 三维窗口使用 `mjpython -m humanoid_pc gait --backend virtual_can --viewer`，Linux 图形桌面执行 `hpc gait --viewer`。

`hpc stand` 仍使用 Finch 12 进行 [屈膝起身测试](docs/standing.md)，`hpc demo` 保留固定基座关节演示。

## 12 关节虚拟 CAN

```sh
hpc doctor --backend virtual_can
hpc demo --backend virtual_can
hpc compare
```

浏览器打开 `runs/compare/index.html`，切换关节、播放或拖动时间轴。查看 [多关节指南](docs/virtual-can.md) 了解路由、批量标定、丢帧保护、3D 窗口和定时线程。以下示例改用 `backend="mujoco"` 即可直连同一动力学模型。

```python
from humanoid_pc import Robot
from humanoid_pc.demo import march

with Robot(backend="virtual_can") as robot:
    for i in range(1, 1001):
        state = robot.step(march(i * robot.dt))
    print(state.position["left_knee"], state.imu)
```

## 单电机台架

```sh
hpc can demo
hpc can doctor
hpc can calibrate --out runs/elbow.json
hpc can doctor --calibration runs/elbow.json
```

以上命令使用进程内虚拟电机。标定文件只创建一次，已有文件不会被覆盖。参阅 [CAN 台架指南](docs/can.md) 了解 Linux vcan、故障注入和实机只读限制。

## MuJoCo 仿真结果

`hpc demo` 默认按 2 毫秒一步运行 6 秒仿真，共 3,000 步。500 Hz 表示仿真频率，电脑实际耗时随性能变化。

- 用浏览器打开 `runs/finch/tracking.svg`。橙色是目标角度，青色是实际角度，RMSE 是均方根误差，各图纵轴独立缩放。
- 用表格软件打开 `runs/finch/trace.csv`。每行记录时间、各关节目标角、实际角、角速度和指令力矩。
- 用 `hpc demo --backend mock --out runs/mock` 比较独立虚拟电机与多体动力学。重复使用同一输出目录会覆盖上述两个文件。

## 打开动画窗口

```sh
# macOS
mjpython -m humanoid_pc demo --viewer --seconds 20
# Linux 图形桌面
hpc demo --viewer --seconds 20
```

窗口需要 OpenGL。无图形桌面时直接执行 `hpc demo` 即可。

## 写第一个控制程序

```python
from humanoid_pc import Robot

robot = Robot(backend="mujoco")
goal = robot.get_state().position
for tick in range(500):
    goal["left_elbow"] = -0.6 * (tick + 1) / 500
    state = robot.step(goal)
print(state.time, state.position["left_elbow"])
```

每一步提交完整关节目标，单位为弧度。修改 [YAML](src/humanoid_pc/assets/finch.yaml) 和 [MJCF](src/humanoid_pc/assets/finch.xml) 后，用 `hpc doctor --config 文件路径` 校验，再用 `Robot(config="文件路径")` 加载。内置演示固定使用 Finch。状态异常会锁定控制器，排除原因后重新创建实例。请勿用 Finch 控制器驱动真实电机。
