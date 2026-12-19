# A7 Lite 机械臂

A7 Lite 机械臂文档。

## 快速开始

```python
from linkerbot_arm import A7lite, PollingPlan

with A7lite(
    side="left",
    interface_name="can0",
) as arm:
    arm.start_polling(PollingPlan(joint_state_hz=300, temperature_hz=1))
    arm.enable()  # 使能机械臂所有 7 个关节电机
    arm.home()  # 将机械臂移动到零位
    arm.disable()  # 失能机械臂所有 7 个关节电机
```

### 构造参数

| 参数             | 类型                    | 默认值            | 说明                    |
| ---------------- | ----------------------- | ----------------- | ----------------------- |
| `side`           | `"left"` \| `"right"`   | 必填              | 左臂或右臂              |
| `interface_name` | `str`                   | 必填              | CAN 接口名，如 `"can0"` |
| `interface_type` | `str`                   | `"socketcan"`     | CAN 接口类型            |
| `tcp_offset`     | `list[float]`           | `[0.0, 0.0, 0.0]` | TCP 偏移量              |
| `world_frame`    | `"urdf"` \| `"maestro"` | `"urdf"`          | 世界坐标系约定          |

构造时会自动检查所有 7 个电机是否在线。

**前置依赖：** A7 Lite 依赖 Pinocchio 进行运动学计算，需要安装 `kinetix` 可选依赖：

安装方法见[安装与环境配置](../../../../INSTALLATION.md)。

> **Windows 用户**：Pinocchio 不支持 pip 安装，请使用 `conda install pinocchio -c conda-forge`。

**异常：**

- `ImportError`: 未安装 `kinetix` 可选依赖（Pinocchio）
- `ValueError`: `side` 或 `world_frame` 参数非法
- `StateError`: 电机未响应 CAN 总线 / 上报数据超时

> **URDF 文件路径**：`src/linkerbot_arm/arm/kinetix/urdf/a7_lite__left.urdf` 和 `a7_lite__right.urdf`

## 坐标系说明

A7 Lite 支持两种世界坐标系，通过 `world_frame` 参数选择。

### URDF 坐标系（默认）

URDF 模型文件的坐标系，原点位于机器人左右臂肩关节连线中点处，如图所示：

<p align="center">
  <img src="../../images/coordinate_urdf.png" alt="coordinate" width="30%" />
</p>

- **X 轴**：机器人背后指向机器人前方为 X 轴正方向
- **Y 轴**：机器人视角左手边（面对机器人站立右手边）为 Y 轴正方向
- **Z 轴**：由右手定则确定上方为 Z 轴正方向
- **Rx, Ry, Rz**：表示按照 Z,Y,X 轴顺序，逆时针为正进行旋转

### Maestro 坐标系

Maestro 坐标系，相对 URDF 坐标系进行了两步变换，如图所示：

<p align="center">
  <img src="../../images/coordinate_maestro.png" alt="coordinate" width="30%" />
</p>

1. **原点平移**：将世界坐标原点从基座中心平移到 Joint 2（肩部第二关节）中心处
2. **Z 轴旋转 90°**：在新原点将 URDF 坐标轴绕 Z 轴逆时针旋转 +90°

变换后：

- **X 轴**：机器人视角右手边（面对机器人站立左手边）为 X 轴正方向
- **Y 轴**：机器人背后指向机器人前方，为 Y 轴正方向
- **Z 轴**：由右手定则确定上方为 Z 轴正方向

> **注意**：这两种坐标的定义方式主要影响`move_p`和`move_l`涉及到`Pose`的部分，不影响`move_j`控制

## 关节定义

### 零位定义

所有关节角度为 `[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]` 时，机械臂应当处于"自然下垂"姿态（关节相互垂直）；调用 `home()` 可回到零位，如下图所示：

<p align="center">
  <img src="../../images/a7_lite_zero_point.png" alt="home" width="30%" />
</p>

### 角度正方向定义

角度正方向遵从**右手定则**：以右手拇指指向旋转轴正方向，四指弯曲方向为正角度增大方向。

由于 URDF 中各关节轴可能为负方向（如 `0 -1 0`），实际正角度方向与直觉相反：

- **轴为 `0 -1 0`（Y 轴负方向）**：发送更大角度时，关节绕 Y 轴**负**方向旋转，即 Y 轴正方向指向自己时顺时针旋转。
- **轴为 `-1 0 0`（X 轴负方向）**：发送更大角度增大时，关节绕 X 轴**负**方向旋转，即 X 轴正方向指向自己时顺时针旋转。
- **轴为 `0 0 1`（Z 轴正方向）**：发送更大角度时，关节绕 Z 轴正方向旋转，即从上方看为逆时针。

### A7 Lite 左臂关节一览（URDF 坐标系）

| 索引 | 关节名称 | 物理含义             | 旋转轴（URDF）         | 角度范围（rad） |
| ---- | -------- | -------------------- | ---------------------- | --------------- |
| 0    | L1_JOINT | 肩部俯仰             | Y 轴负方向（`0 -1 0`） | [-2.18, 3.75]   |
| 1    | L2_JOINT | 肩部横滚             | X 轴负方向（`-1 0 0`） | [-3.33, 0.19]   |
| 2    | L3_JOINT | 肩部偏转（上臂扭转） | Z 轴正方向（`0 0 1`）  | [-2.26, 2.26]   |
| 3    | L4_JOINT | 肘部俯仰             | Y 轴负方向（`0 -1 0`） | [-0.78, 1.74]   |
| 4    | L5_JOINT | 肘部偏转（前臂扭转） | Z 轴正方向（`0 0 1`）  | [-2.96, 2.96]   |
| 5    | L6_JOINT | 腕部俯仰             | Y 轴负方向（`0 -1 0`） | [-1.57, 1.57]   |
| 6    | L7_JOINT | 腕部横滚             | X 轴负方向（`-1 0 0`） | [-1.57, 1.57]   |

### A7 Lite 右臂关节一览（URDF 坐标系）

| 索引 | 关节名称 | 物理含义             | 旋转轴（URDF）         | 角度范围（rad） |
| ---- | -------- | -------------------- | ---------------------- | --------------- |
| 0    | R1_JOINT | 肩部俯仰             | Y 轴正方向（`0 1 0`）  | [-3.75, 2.18]   |
| 1    | R2_JOINT | 肩部横滚             | X 轴负方向（`-1 0 0`） | [-0.19, 3.33]   |
| 2    | R3_JOINT | 肩部偏转（上臂扭转） | Z 轴正方向（`0 0 1`）  | [-2.26, 2.26]   |
| 3    | R4_JOINT | 肘部俯仰             | Y 轴正方向（`0 1 0`）  | [-1.74, 0.78]   |
| 4    | R5_JOINT | 肘部偏转（前臂扭转） | Z 轴正方向（`0 0 1`）  | [-2.96, 2.96]   |
| 5    | R6_JOINT | 腕部俯仰             | Y 轴正方向（`0 1 0`）  | [-1.57, 1.57]   |
| 6    | R7_JOINT | 腕部横滚             | X 轴负方向（`-1 0 0`） | [-1.57, 1.57]   |

## Pose（TCP 位姿）表示

`Pose` 表示 TCP（Tool Center Point，工具中心点）位姿，是一个 Pydantic 模型，包含 6 个字段：

```python
from linkerbot_arm import Pose

pose = Pose(x=0.3, y=0.1, z=0.5, rx=0.0, ry=0.5, rz=0.0)
```

| 字段          | 含义                                   | 单位        |
| ------------- | -------------------------------------- | ----------- |
| `x`, `y`, `z` | 空间坐标位置                           | 米（m）     |
| `rx`          | 绕 X 轴旋转（Roll），范围 [-π, π]      | 弧度（rad） |
| `ry`          | 绕 Y 轴旋转（Pitch），范围 [-π/2, π/2] | 弧度（rad） |
| `rz`          | 绕 Z 轴旋转（Yaw），范围 [-π, π]       | 弧度（rad） |

- 姿态使用**外旋 ZYX 欧拉角**表示：先绕世界坐标轴的 Z 轴旋转 rz，再绕世界坐标轴的 Y 轴旋转 ry，最后绕世界坐标轴的 X 轴旋转 rx。

## 生命周期管理

### API 参考

| 方法               | 说明                                                                    |
| ------------------ | ----------------------------------------------------------------------- |
| `enable()`         | 逐轴使能并确认，缺失反馈仅警告并继续；保留已使能轴及软件停止锁，详见[状态读取](state.md)。 |
| `disable()`        | 失能所有 7 个关节电机。                                                 |
| `emergency_stop()` | 锁存软件停止，各模式发送保持命令；不会定时自动恢复。 |
| `calibrate_zero()` | 将当前位置设为零位。**需要机械臂处于失能状态。**                        |
| `reset_error()`    | 重置所有关节的错误状态。                                                |
| `close()`          | 等待运动 worker 和参数恢复完成，再停止轮询和关闭 CAN；使用 `with` 自动调用，关闭失败可重试。 |

### 注意事项

1. 重复 `arm.enable()` 会核对驱动器状态，不会先失能；`reset_error()` 须在确认失能后单独执行。
2. 设置零位需要机械臂处于**失能**状态。
3. 停止后显式调用 `resume()` 才能接收新目标。
4. `close()` 不自动失能；关闭开始后拒绝新运动，不能从运动 worker 内调用。

## 控制模式

A7 Lite 支持三种控制模式（扩展帧协议的 `run_mode` / `0x7005`）：

| 模式 | `ControlMode` | `run_mode` | 说明 |
| ---- | ------------- | ---------- | ---- |
| Profile Position | `PP` | `1` | 默认。`move_j` / `move_p` / `move_l` / `home` 支持 PP 和全轴 CSP |
| 运控（MIT 控制律） | `MIT` | `0` | 主机周期下发 `(p, v, kp, kd, t_ff)`，见下方 |
| Cyclic Sync Position | `CSP` | `5` | 可由 SDK 规划轨迹，也可由调用方周期写 `loc_ref`；用 `limit_spd` 限速 |

> **注意**：此处的 `MIT` 是私有协议下的**运控模式**，不是说明书中需切协议、改用标准帧的「MIT 协议」（通信类型 25）。SDK 不切换私有协议。

`ControlMode` 可从 `linkerbot_arm` 导入：

```python
from linkerbot_arm import ControlMode
```

首次从失能状态调用 `enable()` 时按已配置模式准备驱动器，未配置则默认 `PP`。切换到不同模式需要先显式 `disable()`；设置完成后由调用方 `enable()`。设置相同模式只读回核对。

### MIT / 运控模式用法

```python
from linkerbot_arm import A7lite, ControlMode, PollingPlan

with A7lite(side="left", interface_name="can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=300, temperature_hz=1))
    arm.set_control_mode(ControlMode.MIT)
    arm.enable()

    q = arm.get_angles()
    # 以 ≥100 Hz 周期调用；丢帧会导致力矩指令中断
    arm.set_mits(
        positions=q,
        velocities=[0.0] * 7,
        kps=[20.0] * 7,   # [0, 500]
        kds=[1.0] * 7,    # [0, 5]
        torques=[0.0] * 7,  # [-14, 14] N·m
    )
```

- `set_mits(...)`：向 7 个关节各发一帧通信类型 1。
- MIT 模式下不要调用 `move_j` / `_set_angles` / `set_csp_angles`（会抛 `StateError`）；PP / CSP 模式下不要调用 `set_mits`。
- 帧内 `kp`/`kd` 与 PP/CSP 的 `set_position_kps` / `set_velocity_kps`（寄存器 `0x701E` 等）不是同一套参数。
- 控制律：`t_ref = kd*(v_des-v) + kp*(p_des-p) + t_ff`。

### CSP 模式用法

```python
from linkerbot_arm import A7lite, ControlMode, PollingPlan

with A7lite(side="left", interface_name="can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=300, temperature_hz=1))
    arm.set_control_mode(ControlMode.CSP)
    arm.enable()
    arm.set_limit_spds([2.0] * 7)       # 0x7017，范围 [0, 33] rad/s
    arm.set_position_kps([25.0] * 7)    # 可选，位置环刚度

    q = arm.get_angles()
    # 以 ≥100 Hz 周期调用
    arm.set_csp_angles(q)
```

- `set_limit_spds`：CSP 速度上限（不是 PP 的 `set_velocities` / `0x7024`）。
- `set_csp_angles`：写 `loc_ref`（`0x7016`）；要求当前为 `ControlMode.CSP`。
- CSP 下驱动不做 PP 梯形规划；跟踪质量取决于上位机发点频率与平滑度。
- `emergency_stop()` 按各关节当前模式分别保持：PP/CSP 仅发送当前位置保持目标，不写速度上限；MIT 发 Type1 当前位置保持（`v=0`，`t_ff=0`），`kp` 至少 20、`kd` 至少 1。混合模式逐关节处理。
- 停止状态持续锁存，`_set_angles()`、`set_mits()`、`set_csp_angles()`、`stream_joint_targets()` 和普通运动均拒绝新目标。停止中设置 PP/CSP 速度只保存恢复配置，有效速度仍为 0。
- 显式 `resume()` 仅释放目标入口。回零完成仍需反馈确认实际到位。
- 单轴保持命令失败时，仍尝试保持其他关节并报告错误；软件停止不自动发送失能帧。
- 这些命令请求电机保持，不是硬件急停回路或物理停止确认；负载下保持效果和 MIT 增益须在对应设备上验收。

### 逐关节模式与混合控制

`set_control_modes(modes)` 接收 7 个 `ControlMode`，顺序与关节索引一致。
`control_modes` 返回当前配置的副本；未配置时为 `None`。改变模式要求所有关节已失能；
模式写入后调用 `enable()` 再开始周期发送。

```python
arm.set_control_modes([ControlMode.MIT] * 3 + [ControlMode.CSP] * 4)
arm.set_limit_spds([2.0] * 7)
arm.enable()
# 每个控制周期调用；先以当前角度作为目标，再按规划逐步更新。
arm.stream_joint_targets(
    arm.get_angles(),
    kps=[20.0] * 7,
    kds=[1.0] * 7,
    velocities=[0.0] * 7,
    torques=[0.0] * 7,
)
```

`stream_joint_targets` 对 MIT 关节发送 Type1，对 PP/CSP 关节写入角度寄存器。
速度、kp、kd、前馈力矩参数只用于 MIT 关节；PP/CSP 的速度上限和 PID 参数通过各自设置方法配置。
所有列表必须包含 7 个值；默认检查关节角限制。即使关闭软限位检查，非有限或无法编码的角度也会在整批发送前被拒绝。

`set_mits` 要求全部关节为 MIT，`set_csp_angles` 要求全部关节为 CSP。
`_set_angles` 保留既有 PP/ROS2 调用方式，有 MIT 关节时会拒绝寄存器角度控制。
这些流式方法每次只发送一个控制周期，不创建后台轨迹或运动计时器。

`emergency_stop()` 持续锁存停止：PP/CSP 只替换旧位置目标；MIT 使用当前位置、零速度、零前馈力矩以及至少 `kp=20`、`kd=1` 保持。
调用 `resume()` 可在当前位置重新接收目标；恢复本身不写电机。
持续发送目标的控制循环应处理停止状态下的 `StateError` 并暂停生产；后续目标不能覆盖停止保持。
需要失能时使用 `disable()`。

## CAN 总线

`interface_name` 指定 CAN 接口名称（如 `"can0"`），`interface_type` 指定接口类型（默认 `"socketcan"`）。

更多信息（包括 Windows 用法）请参阅 [CAN 总线配置](../can.md)。

## 功能模块

| 模块                             | 文档                           |
| -------------------------------- | ------------------------------ |
| 运动控制（move_j/move_p/move_l） | [motion.md](motion.md)         |
| 运动学（FK/IK/关节限位）         | [kinematics.md](kinematics.md) |
| 状态读取（角度/速度/扭矩/温度）  | [state.md](state.md)           |
| 参数配置（速度/加速度/PID）      | [config.md](config.md)         |
