# 状态读取

## 完整状态快照

从各关节缓存组合状态，并通过 FK 计算 TCP 位姿。它不是硬件同步采样，
包含实测角度、速度、扭矩、温度以及主机控制参数；没有实测加速度字段。

```python
from linkerbot_arm import P7, PollingPlan

with P7(side="left", interface_name="can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=300, temperature_hz=1))
    state = arm.get_state()
    print(state.pose)
    print(f"第一个关节实际角度：{state.joint_angles[0].angle:.4f} rad")
```

**返回值**

- `State`: 包含 `pose`、`joint_angles`、`joint_control_angles`、`joint_velocities`、`joint_control_velocities`、`joint_control_acceleration`、`joint_torques`、`joint_temperatures`

### State 数据模型

| 属性                         | 说明                                            |
| ---------------------------- | ----------------------------------------------- |
| `pose`                       | TCP 位姿（Pose）                                |
| `joint_angles`               | 7 个关节的实际角度（list[AngleState]）          |
| `joint_control_angles`       | 7 个关节的控制角度（list[AngleState]）          |
| `joint_velocities`           | 7 个关节的实际速度（list[VelocityState]）       |
| `joint_control_velocities`   | 7 个关节的控制速度（list[VelocityState]）       |
| `joint_control_acceleration` | 7 个关节的控制加速度（list[AccelerationState]） |
| `joint_torques`              | 7 个关节的实际扭矩（list[TorqueState]）         |
| `joint_temperatures`         | 7 个关节的温度（list[TemperatureState]）        |

各子状态模型均包含值字段和 `timestamp`（UNIX 时间戳，秒）。
实测状态的时间戳来自主机解码时刻；控制状态的时间戳来自本地设置或初始化，不能当作硬件采样时间。
V1 的 `joint_control_velocities` 是驱动轨迹速度，V2 的该字段与加速度字段仅为主机缓存。

### 子状态模型字段

| 模型                | 值字段          | 时间戳字段   |
| ------------------- | --------------- | ------------ |
| `AngleState`        | `.angle`        | `.timestamp` |
| `VelocityState`     | `.velocity`     | `.timestamp` |
| `AccelerationState` | `.acceleration` | `.timestamp` |
| `TorqueState`       | `.torque`       | `.timestamp` |
| `TemperatureState`  | `.temperature`  | `.timestamp` |

## 单项状态读取

除 `get_state()` 外，以下方法分别返回单一类型的状态数据，均返回 7 个关节的列表（`get_pose()` 除外）。

```python
from linkerbot_arm import P7, PollingPlan

with P7(side="left", interface_name="can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=300, temperature_hz=1))
    angles = arm.get_angles()
    velocities = arm.get_velocities()
    temps = arm.get_temperatures()
    pose = arm.get_pose()
    print(f"第二个关节实际角度：{angles[1]:.4f} rad")
    print(f"第三个关节实际速度：{velocities[2]:.4f} rad/s")
    print(f"第四个关节实际温度：{temps[3]:.1f} °C")
    print(f"TCP: ({pose.x:.3f}m, {pose.y:.3f}m, {pose.z:.3f}m)")
```

**返回值**

| 方法                         | 返回值               | 单位   |
| ---------------------------- | -------------------- | ------ |
| `get_angles()`               | 7 个关节的实际角度   | rad    |
| `get_control_angles()`       | 7 个关节的控制角度   | rad    |
| `get_velocities()`           | 7 个关节的实际速度   | rad/s  |
| `get_control_velocities()`   | 7 个关节的控制速度   | rad/s  |
| `get_control_acceleration()` | 7 个关节的控制加速度 | rad/s² |
| `get_torques()`              | 7 个关节的实际扭矩   | Nm     |
| `get_temperatures()`         | 7 个关节的温度       | °C     |
| `get_pose()`                 | TCP 位姿             | m, rad |

## 传感器数据与心跳

调用 `start_polling(PollingPlan(...))` 才安排周期查询；`get_*()` 返回最近缓存。

- 前五个 V1 轴：读取压缩量程和 `0x55` 模式寄存器，确认 PP（模式 5）后使用 `0x08` 固定 0 A 电流参考的回包，获取位置、速度、力矩。已有新鲜的 `0x0A` 控制回包时省去本周期的补帧；温度按 `temperature_hz` 单独安排。
- 最后两个 V2 轴：使用 `FF FF FF FF FF FF FF FA` 读取完整状态；新鲜 PTM 控制回包可替代查询。空闲时仍按原有规则发送保持帧满足看门狗。

V1 已失能时才允许从其他模式切换到 PP，并读回确认，不写入 Flash。协议验证失败会报错，不切换方案；运行时反馈持续缺失会记录错误并继续原策略。
使能前先显式启动计划，给腕轴提供空闲保活。只需保活时传 `PollingPlan()`。
`stop_polling()` 同时停止查询与心跳，长期停止可能触发 V2 的通信看门狗。
配置周期是调度目标；主机排队、总线和电机应答会影响实际频率和最大间隔。
V1 回包的位置、速度、力矩分别为 16、12、12 位，具有量化误差；跨轴也不构成硬件同步采样。

```python
from linkerbot_arm import P7, PollingPlan

with P7(side="left", interface_name="can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=300, temperature_hz=1))
    print(arm.get_state())
```

V2 底层 `MotorV2.fault_code` 返回缓存的故障码；整臂 `State` 没有故障码字段。
故障码含义应以对应电机固件的协议说明为准。


软件停止锁住目标入口，取消尚未开始发送的运动目标；查询与必要保持通信继续。仍使能、反馈完整新鲜且 SDK 未检测到故障时，可调用 `arm.resume()` 恢复新指令接收，不回零、不重新使能、不重放旧目标。位置反馈过期时报告保持未确认；已发出的帧不可撤回，保持使能不等于已经物理停止。
