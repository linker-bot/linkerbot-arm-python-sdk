# 状态读取

## 使能反馈与软件停止

四款型号统一支持 `get_enable_state(refresh=True, timeout=1.0)`，返回 J1～J7 的实际使能状态、CAN ID、主机单调接收时间和查询错误。`enabled` 为 `True`、`False` 或 `None`（未知）；`state` 为 `enabled`、`disabled`、`partial` 或 `unknown`，超过 0.5 s 的反馈不算当前状态。`timeout` 是单关节回复等待时间；`refresh=False` 只读缓存，不发 CAN 请求。

`enable()` 逐轴确认。没有确认反馈时，记录关节号和 CAN ID 后继续；返回值仍为 `None`。CAN 发送失败、模式冲突和驱动故障仍会报错。每轴的 `motion_ready` 和 `motion_blocked_by` 说明该驱动的反馈和 SDK 位置目标检查是否都通过。

`set_joint_angles({4: 0.15})` 只给 J4 下发 0.15 弧度的位置目标，检查该轴的使能、模式、故障和限位。`set_angles()`、`move_j()`、`move_p()` 和 `move_l()` 必须等七轴全部就绪。

`is_software_stopped()` 只读取当前 SDK 会话的软件停止锁，不访问总线，不代表物理急停按钮或实物已停稳。`emergency_stop()` 会打断使能等待，取消尚未发送的使能帧，并尝试保持可能已使能的轴。模式、位置或保持发送未确认时会指出对应轴，不因缺回包自动失能。`enable()` 不解锁，恢复入口仍为 `resume()`。协议来源、时间戳和兼容性见[统一接口说明](../../../../ENABLE_STATE.md)。

## 反馈新鲜度

高频发布使用 `arm.get_snapshot()`，返回完整七轴快照和最早的主机单调接收时间；
`feedback.is_fresh(0.5)` 同时检查连接、完整性、有限数值和所有字段的年龄。
该方法不发 CAN 请求，也不计算正运动学，完整字段和限制见[反馈接口说明](../../../../FEEDBACK.md)。
原有数组与 `get_state()` 仍按缓存返回，不自动保证新鲜度。


## 完整状态快照

一次性读取完整的机械臂状态，包含 TCP 位姿、所有关节的角度、速度、加速度、扭矩和温度。

```python
from linkerbot_arm import A7, PollingPlan

with A7(side="left", interface_name="can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=300, temperature_hz=1))
    arm.enable()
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
from linkerbot_arm import A7, PollingPlan

with A7(side="left", interface_name="can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=300, temperature_hz=1))
    arm.enable()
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

## 传感器数据

A7 使用控制回包与自适应补帧采集传感器数据，`get_*()` 返回最近接收的实测值。下表是 `PollingPlan(joint_state_hz=300, temperature_hz=1)` 的配置示例。

| 数据类型 | 单位  | 示例目标周期 |
| -------- | ----- | ------------ |
| 角度     | rad   | 约 3.33 ms（300 Hz） |
| 速度     | rad/s | 约 3.33 ms（300 Hz） |
| 扭矩     | Nm    | 约 3.33 ms（300 Hz） |
| 温度     | °C    | 1000 ms      |

正常查询按固定单调时钟相位推进下一周期；排队中的查询保留寄存器占用，实际发送完成后才开始回复超时。
超时后等待一个配置周期重试；调度迟到时不追赶补发。实际频率受线程调度、
发送排队、总线带宽和电机回复能力限制，这些配置不是最大延迟或频率保证。
不同字段和不同关节独立更新，不能把一次缓存读取理解为同步采样。
判断数据年龄时应使用 `get_snapshot()` 的接收时间，增加读取或 ROS 发布频率不会刷新缓存。

启动联合轮询时逐轴读取压缩量程和 `0x55` 控制模式，确认在 PP（模式 5）后验证完整 `0x08` 回包。如果不在 PP，仅在确认关节已失能后切换并读回验证；不写入 Flash。
`0x08` 写入固定 0 A 电流参考；它的 8 字节回包同时提供实测位置、速度和力矩，不提供实测电流。
位置按 16 位、速度和力矩按 12 位解码，使用实测量程。已有新鲜的 `0x0A` 位置控制回包时，
本周期省去一次 `0x08`；上一个周期的 `0x08` 回包不会跳过本周期的查询。

启动时量程、PP 模式或完整回包验证不通过会报错；运行期间持续缺少完整反馈时记录错误并继续原策略。
`stop_polling()` 停止后台查询，失能按 `disable()` 处理。
角度、速度和力矩由 `joint_state_hz` 一起配置；只需要角度时仍用 `get_angles()` 读取联合反馈缓存。

```python
from linkerbot_arm import A7, PollingPlan

with A7(side="left", interface_name="can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=200, temperature_hz=0.5))
    arm.enable()
    arm.home()
```


软件停止锁住目标入口，取消尚未开始发送的运动目标；查询与必要保持通信继续。仍使能、反馈完整新鲜且 SDK 未检测到故障时，可调用 `arm.resume()` 恢复新指令接收，不回零、不重新使能、不重放旧目标。位置反馈过期时报告保持未确认；已发出的帧不可撤回，保持使能不等于已经物理停止。
