# humanoid-pc-controller

**[English](README.md)** · [快速开始](#快速开始) · [行走控制原理](docs/walking.md) · [参与开发](CONTRIBUTING.md) · [MIT 许可证](LICENSE)

在笔记本上运行 18 关节人形机器人 Finch。它能在 MuJoCo 中交替迈步，前进一米后收步站稳。你可以切换关节力矩直连和 18 个虚拟 CAN 电机，对比两条控制路径的效果。

**V0.8 实时遥控与导航** · [操作说明和实测结果](docs/live.md) · WASD、Xbox 手柄、急停、目标点和移动障碍物让行。

![Finch 18 在 MuJoCo 中交替行走 12 步，收步后双脚站稳](docs/walk.gif)

*Finch 18 · 虚拟 CAN · 4 倍速播放 · 仿真时长 34.6 秒*

**全身运动仅在仿真中验证。** 运行示例无需实机、CAN 适配器、ROS 或模型训练。独立的 Linux SocketCAN 台架用于单电机诊断，尚未验证真实机器人行走。

## 快速开始

准备 Python 3.11–3.13 和 C++17 编译器。macOS 需安装 Xcode 命令行工具。Ubuntu 需安装 `build-essential python3-dev python3-venv`，开发头文件应与 Python 版本一致。

克隆仓库，在虚拟环境中运行行走示例。

```sh
git clone https://github.com/lvmtl/humanoid-pc-controller.git
cd humanoid-pc-controller
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install .
hpc walk --backend virtual_can
```

用浏览器打开 **`runs/walk_virtual_can/index.html`**，拖动时间轴查看足底载荷、离地高度和零力矩点（ZMP）。同目录的 `summary.json` 保存验收结果，`walk.csv` 保存 500 Hz 原始数据。使用 `--out` 可为不同实验指定独立目录。

### 实时遥控与目标点导航

在桌面窗口按住 W/S 前进或后退，A/D 侧移，Q/E 转向，左 Shift 加速。按空格锁定急停，站稳并松开方向键后按 R 复位。Xbox 左摇杆平移，右摇杆转向，B 急停，回中后按 Start 复位。

```sh
hpc teleop --input keyboard
hpc teleop --input xbox
```

无屏幕、无手柄时可直接执行下面两条命令。第一条测试切速、半步急停与恢复。第二条让 Finch 避让横穿的圆柱，再走到目标点。

```sh
hpc teleop --input demo --out runs/remote
hpc navigate --goal 0.60 0.04 --obstacle 0.62 -1 0 0.10 0.065 --out runs/crossing
```

打开 `runs/crossing/index.html` 查看回放。导航使用仿真中已知的障碍物位置和速度。普通换向在下一次抬脚前生效。急停会停止水平摆动、放下悬空脚并保持平衡。详见[控制时序与边界](docs/live.md)。

### 用速度指令连续换向

下面的命令让 Finch 向左走弧线、斜向后退、原地右转，最后双脚站稳。每段依次填写机身前向速度、左向速度（米/秒）、左转角速度（弧度/秒）和时长（秒）。

```sh
hpc omni --backend virtual_can --cmd 0.035 0.007 0.045 6 --cmd -0.025 -0.006 0 4 --cmd 0 0 -0.04 4
```

打开 `runs/omni_virtual_can/index.html` 回放。速度上限分别为 ±0.035、±0.007、±0.045。每段时长为正偶数，总计不超过 60 秒。指令提前给定，支持末尾添加零速保持。详见[全向控制与验收](docs/omni.md)。

<details>
<summary>打开三维窗口或调整步态参数</summary>

```sh
# macOS
mjpython -m humanoid_pc walk --backend virtual_can --viewer

# Linux 图形桌面
hpc walk --backend virtual_can --viewer

# 使用 MuJoCo 直连，走 40 厘米
hpc walk --distance 0.4 --length 0.08 --cadence 30 --lift 0.04 --out runs/short
```

距离、标称步长和抬脚高度的单位均为米，步频单位为步/分钟。三维窗口需要 OpenGL。没有图形桌面时，去掉 `--viewer` 即可。

</details>

## 如何判断走完了一米？

程序根据脚底离地、前移、重新承重和另一只脚的支撑情况计步。行走距离由浮动基座最后两秒的平均位置与起点之差计算。下表来自 Apple Silicon 上的 v0.6.0 本地仿真，使用 Python 3.13 和 MuJoCo 4.2.0。

| 指标 | MuJoCo 直连 | 虚拟 CAN |
| --- | ---: | ---: |
| 实测交替步数 | 12 | 12 |
| 前进距离 | 1.00001 米 | 1.00002 米 |
| 躯干最大倾角 | 0.63° | 0.64° |
| ZMP 跟踪均方根误差 | 12.43 毫米 | 12.74 毫米 |
| 最后两秒前后位置变化范围 | 0.44 毫米 | 0.54 毫米 |

[步态规划器](src/humanoid_pc/walk.py) 使用线性倒立摆模型（LIPM），预瞄未来两秒的 ZMP 轨迹。[关节控制器](src/humanoid_pc/gait.py) 结合逆运动学、IMU 和足底载荷反馈计算力矩。[验收程序](src/humanoid_pc/walk_report.py) 独立检查实际运动。模型假设地面平坦、传动理想，详见[实验条件与判定阈值](docs/walking.md)。

## 按目标选择示例

| 实验 | 命令 | 说明 |
| --- | --- | --- |
| 直接控制关节力矩行走 | `hpc walk` | [连续行走](docs/walking.md) |
| 单步、单脚悬停或原地踏步 | `hpc gait --mode step` | [Finch 18 步态](docs/gait.md) |
| 从屈膝姿势起身并承受外力 | `hpc stand --push 20` | [Finch 12 站立](docs/standing.md) |
| 对比固定基座下的关节轨迹 | `hpc compare` | [虚拟总线](docs/virtual-can.md) |
| 校验自定义固定基座模型 | `hpc doctor --config robot.yaml` | [模型配置](docs/configuration.md) |
| 测试单个虚拟达妙电机 | `hpc can demo` | [CAN 台架](docs/can.md) |

## 参与开发

执行 `python -m pip install -e '.[dev]'` 和 `python -m pytest -q`。Linux 内核 vcan 测试需单独启用。另见[贡献指南](CONTRIBUTING.md)、[持续集成配置](.github/workflows/ci.yml)和[版本记录](CHANGELOG.md)。
