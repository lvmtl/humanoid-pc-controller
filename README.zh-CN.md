# humanoid-pc-controller 中文指南

[English](README.md) · [配置规范](docs/configuration.md) · [贡献指南](CONTRIBUTING.md)

在电脑上用 Python 指定关节角度，由 C++17 计算力矩。可在 MuJoCo 和虚拟电机之间切换，直接对比关节跟踪曲线。无需实机、ROS 或额外下载模型。

![Finch 在 MuJoCo 中摆臂和交替抬腿](docs/finch.gif)

**v0.1.0 仅用于仿真。** 自带的 Finch 模型固定躯干，左右各有肩、肘、腕、髋、膝、踝六个单轴关节。双脚悬空，关闭碰撞。演示用于检查关节跟踪，尚未实现站立平衡、行走、实机总线或硬实时调度。

## 快速开始

建议使用 Python 3.11–3.13。macOS 需要 Xcode 命令行工具，Ubuntu 需要 C++17 编译器、对应的 Python 开发头文件和 venv。进入仓库目录执行以下命令。

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -U pip
python -m pip install .
hpc doctor
hpc demo
```

默认按 2 毫秒一步运行 6 秒仿真，共 3,000 步。500 Hz 表示仿真频率，电脑实际耗时随性能变化。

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

每一步提交完整关节目标，单位为弧度。修改 [YAML](src/humanoid_pc/assets/finch.yaml) 和 [MJCF](src/humanoid_pc/assets/finch.xml) 后，用 `hpc doctor --config 文件路径` 校验，再用 `Robot(config="文件路径")` 加载。内置演示固定使用 Finch。状态异常会锁定控制器，排除原因后重新创建实例。请勿将本版本直接接入真实电机。
