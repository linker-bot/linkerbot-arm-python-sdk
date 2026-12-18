# LinkerBot Arm Python SDK

[English](README.md) | 简体中文

用于 **A7、A7lite、P7、H75** 机械臂的 Python SDK，支持关节控制、状态读取和正逆运动学。
A7lite 支持 MIT/CSP、逐关节模式与混合控制，见 [控制模式](docs/zh/src/reference/a7lite/README.md#控制模式)。
Python 3.10+；发行包名为 `linkerbot-arm`，导入名为 `linkerbot_arm`。
四款机械臂默认使用 `CANTransport`；设置 `LINKERBOT_ARM_TRANSPORT=dispatcher`
可显式使用低层后端。见 [后端选择](docs/TRANSPORT.md)。

## 安装

Arm 1.0.1 发布到 PyPI 后，安装正式版：

```bash
python -m pip install "linkerbot-arm[kinetix]==1.0.1"
python -m pip check
```

SDK 基础依赖为 NumPy >=1.24、SciPy >=1.10、Pydantic 2.x，以及
`linkerbot-transport[can]`。源码仓库为
[linker-bot/linkerbot-arm-python-sdk](https://github.com/linker-bot/linkerbot-arm-python-sdk)，
默认分支为 `main`；发行包为 `linkerbot-arm`，导入为 `linkerbot_arm`。
从 GitHub 获取并安装源码：

```bash
git clone --branch main https://github.com/linker-bot/linkerbot-arm-python-sdk.git
cd linkerbot-arm-python-sdk
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[kinetix]'
```

详细环境配置见[安装指南](docs/INSTALLATION.md)。

四款机械臂的构造函数均需要 Pinocchio；当前验证基线为 Pinocchio 4.1.0。
`kinetix` extra 声明 `pin>=4.1.0`，只负责 pip 安装依赖，不开关 SDK 的运动学功能。
已有兼容 Pinocchio 时可安装基础包 `python -m pip install -e .`。
ROS2 Jazzy 的已验证组合和独立部署锁见 [ROS2 接入](docs/ROS2.md)；
ROS2 环境使用基础包及兼容的系统 Pinocchio。

## 快速开始

先完成 [CAN 配置](docs/zh/src/reference/can.md)，连接并上电机械臂：

```python
from linkerbot_arm import A7, PollingPlan

with A7(side="left", interface_name="can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=100, temperature_hz=1))
    previous = arm.get_snapshot()
    sample = arm.wait_for_snapshot(previous, timeout=0.1)
    if sample.snapshot_sequence != previous.snapshot_sequence and sample.angles is not None:
        print(sample.angles, sample.measured_speeds, sample.torques)
```

使用 A7lite、P7 或 H75 时，将 `A7` 换成对应类；右臂使用 `side="right"`。
构造时会打开 CAN、检查电机并读取初始状态，`with` 退出时关闭连接。
本分支的 P7 默认核对第 6、7 关节的 PTM 控制模式和电流环增益，发现不符时抛出 `StateError`，不改写 Flash。
仅在维护时分别使用 `configure_v2_ptm=True` 和 `apply_v2_current_loop_patch=True` 授权模式迁移和增益更新。
连接前注意检查进程是否继承了 `LINKERBOT_P7_V2_CURRENT_LOOP_PATCH=1`。已发布的 1.0.1 仍可能自动改写这两项配置。
运动前须显式设置速度和加速度，详见 [P7 API](docs/zh/src/reference/p7/README.md)。

`set_angles()` 直接提交七轴目标，不做 SDK 轨迹规划；`move_j()` 规划到关节终点；
`move_p()` 规划到末端终点，不保证走直线；`move_l()` 要求末端走直线。
上例只读取反馈；等待超时时快照序号不变。软件急停后用 `resume()` 显式恢复，
不会重放旧目标或回零。见[迁移说明](docs/MIGRATION.md)。

H75 支持 PP/CSP 与前两关节抱闸，电流通过 `get_currents()` 返回，扭矩暂不可用。
默认缩放参数沿用上游已测试分支，使用前应核对型号与固件。

常用导入：

```python
from linkerbot_arm import A7, A7lite, P7, H75, ControlMode, Pose
from linkerbot_arm.arm import State, WayPoint
```

## 文档

- [安装与环境配置](docs/INSTALLATION.md)
- [A7 API](docs/zh/src/reference/a7/README.md)
- [A7lite API](docs/zh/src/reference/a7lite/README.md)
- [P7 API](docs/zh/src/reference/p7/README.md)
- [H75 API](docs/zh/src/reference/h75/README.md)
- [CAN 接口](docs/zh/src/reference/can.md)
- [CAN 后端选择与故障恢复](docs/TRANSPORT.md)
- [反馈新鲜度与轻量状态接口](docs/FEEDBACK.md)
- [ROS2 接入](docs/ROS2.md)
- [从旧 SDK 迁移](docs/MIGRATION.md)
- [版本变更](CHANGELOG.md)

项目专属的开发与测试说明见[开发检查](DEVELOPMENT.md)。

## 贡献与许可证

欢迎用中文或英文参与贡献，请遵循[Linkerbot 贡献指南](https://github.com/linker-bot/.github/blob/main/CONTRIBUTING.md)。
安全问题请按[组织安全策略](https://github.com/linker-bot/.github/blob/main/SECURITY.md)私下报告。

本项目采用 [MIT 许可证](LICENSE)。
