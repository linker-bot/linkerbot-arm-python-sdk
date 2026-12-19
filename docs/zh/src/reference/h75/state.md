# 状态读取

## 使能反馈与软件停止

四款型号统一支持 `get_enable_state(refresh=True, timeout=1.0)`，返回 J1～J7 的实际使能状态、CAN ID、主机单调接收时间和查询错误。`enabled` 为 `True`、`False` 或 `None`（未知）；`state` 为 `enabled`、`disabled`、`partial` 或 `unknown`，超过 0.5 s 的反馈不算当前状态。`timeout` 是单关节回复等待时间；`refresh=False` 只读缓存，不发 CAN 请求。

`enable()` 逐轴确认。没有确认反馈时，记录关节号和 CAN ID 后继续；返回值仍为 `None`。CAN 发送失败、模式冲突和驱动故障仍会报错。每轴的 `motion_ready` 和 `motion_blocked_by` 说明该驱动的反馈和 SDK 位置目标检查是否都通过。 运行模式缺少回读的轴暂不可运动，即使它已报告使能。

`set_joint_angles({4: 0.15})` 只给 J4 下发 0.15 弧度的位置目标，检查该轴的使能、模式、故障和限位。`set_angles()`、`move_j()`、`move_p()` 和 `move_l()` 必须等七轴全部就绪。

H75 整臂运动与 `resume()` 还要求 J1/J2 均已使能，并且 SDK 已在本轮使能后成功发送对应的松闸指令。重新使能、请求抱闸或失能、观察到失能反馈，都会使旧的松闸发送记录失效。`get_enable_state()` 只读驱动使能状态，不发送松闸指令，也不表示机械抱闸已打开。遇到松闸待发送提示，应在停稳后调用 `enable()` 补齐。

`is_software_stopped()` 只读取当前 SDK 会话的软件停止锁，不访问总线，不代表物理急停按钮或实物已停稳。`emergency_stop()` 会打断使能等待，取消尚未发送的使能帧，并尝试保持可能已使能的轴。模式、位置或保持发送未确认时会指出对应轴，不因缺回包自动失能。`enable()` 不解锁，恢复入口仍为 `resume()`。协议来源、时间戳和兼容性见[统一接口说明](../../../../ENABLE_STATE.md)。

H75 反馈提供角度、速度、电流和温度。电流不等于关节扭矩；当前没有可靠的 Nm 换算参数。


```python
from linkerbot_arm import H75, PollingPlan

with H75("left", "can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=300, temperature_hz=0.5))
    print(arm.get_angles())
    print(arm.get_currents())
    state = arm.get_state()
    assert state.joint_torques is None
```

| 方法 | 返回值/单位 |
| --- | --- |
| `get_angles()` | 7 个实测角度，rad |
| `get_velocities()` | 7 个实测速度，rad/s |
| `get_currents()` | 7 个电流，A |
| `get_current_states()` | 7 个 `CurrentState`，字段 `current`（A）和 `timestamp`（UNIX 秒） |
| `get_temperatures()` | 7 个温度，°C |
| `get_pose()` | 根据角度缓存计算的 TCP `Pose` |
| `get_control_angles()` | 7 个最近接受的目标角度，rad |
| `get_control_velocities()` | 7 个已配置的有效 PP 速度，rad/s；未知时抛出 `StateError` |
| `get_control_acceleration()` | 7 个控制加速度，rad/s² |
| `get_control_decelerations()` | 7 个已配置的减速度，rad/s²；未知时抛出 `StateError` |
| `get_torques()` | 抛出 `StateError`，明确没有可用扭矩，不能把电流当作 Nm |

## 完整状态

`get_state()` 返回与其他型号共用的 `State`：位姿、关节角度、目标角度、实测速度、
控制速度、控制加速度、温度以及 `joint_torques=None`。
尚未配置全部关节的速度时，`joint_control_velocities=[]`，表示不可用；不填入实测速度或伪造默认值。
电流和独立减速度使用上表的专用方法获取，公共 `State` 没有这些字段。

各测量子状态包含值和 `timestamp`。时间戳来自主机处理回复时刻，
控制参数时间戳来自初始化或指令接受时刻；都不是驱动器的硬件同步时间。
`get_state()` 组合多个缓存并做 FK，不保证七关节同时采样。

## 轮询

连接后不自动轮询。显式计划的 `joint_state_hz` 通过 `0x94` 在同一回包中更新位置、速度和电流。启动时逐轴验证完整应答，失败即报错；运行中缺失会记录错误并继续查询。位置命令的确认帧不算测量。

联合帧的编码分辨率由电机配置决定。以减速比 100、6000 RPM、45 A 满量程为例，位置每刻度约 0.000055°、速度约 0.022°/s、电流约 2.75 mA；电流不能当作力矩。

`temperature_hz` 单独安排温度读取。`current_hz` 不高于 `joint_state_hz` 时复用联合帧的电流，否则额外用 `0x04` 查询。角度没有单独的整臂轮询配置。`stop_polling()` 停止查询，失能需调用 `disable()`。配置频率是调度目标。

SocketCAN 后端对 H75 的发送间隔由 300 µs 调整为 200 µs；其他后端保留原间隔。
更短的间隔可能让驱动器漏回包，不能只依据总线占用率决定。高频验收应分别统计
七轴各字段的实际更新率和最长缺口，并检查启动与停止后的单次寄存器读取是否正常。
