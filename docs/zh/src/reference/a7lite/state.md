# 状态读取

## 使能反馈与软件停止

四款型号统一支持 `get_enable_state(refresh=True, timeout=1.0)`，返回 J1～J7 的实际使能状态、CAN ID、主机单调接收时间和查询错误。`enabled` 为 `True`、`False` 或 `None`（未知）；`state` 为 `enabled`、`disabled`、`partial` 或 `unknown`，超过 0.5 s 的反馈不算当前状态。`timeout` 是单关节回复等待时间；`refresh=False` 只读缓存，不发 CAN 请求。

`enable()` 逐轴确认。没有确认反馈时，记录关节号和 CAN ID 后继续；返回值仍为 `None`。CAN 发送失败、模式冲突和驱动故障仍会报错。每轴的 `motion_ready` 和 `motion_blocked_by` 说明该驱动的反馈和 SDK 位置目标检查是否都通过。 公开状态查询只使用现有的主动上报或轮询反馈，不发送关闭上报指令。运行模式缺少回读时，`control_modes` 的相应轴为 `None`。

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
from linkerbot_arm import A7lite, PollingPlan

with A7lite(side="left", interface_name="can0") as arm:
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

各子状态模型（AngleState、VelocityState 等）均包含值字段和 `timestamp`（UNIX 时间戳，秒）。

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
from linkerbot_arm import A7lite, PollingPlan

with A7lite(side="left", interface_name="can0") as arm:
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

显式启动轮询时，A7 Lite 先关闭主动上报，再主动查询完整状态。任一轴探测失败即报错。下表以 `joint_state_hz=300` 为例。

| 数据类型 | 单位  | 反馈目标           |
| -------- | ----- | ------------------ |
| 角度     | rad   | 300 Hz 查询 |
| 速度     | rad/s | 同上               |
| 扭矩     | Nm    | 同上               |
| 温度     | °C    | 同上               |

位置命令的 Type2 回复也同时更新实测角度、速度、力矩；命令目标值不直接写入实测缓存。
本次 A7 Lite 实机的原有主动上报约 100 Hz；400 Hz 位置命令可额外产生约 400 Hz 的三字段回包，
验收时应区分控制回复与主动上报，不能以读取缓存或发布 ROS 消息的次数替代有效更新频率。
本型号已有整帧反馈，不再分别查询速度和力矩。

`get_snapshot()` 只读缓存，不直接发帧。

2026-12-09 对 can2/can3 两台 Lite 的补测，在没有控制命令和查询的共同窗口中运行
60 秒 × 3 轮，七轴三个字段最低接收频率均为 99.95 Hz。
通过易失参数 `0x7026`（`uint16`）实测：值 0 为约 10 ms、值 1 为约 15 ms、
值 2 为约 20 ms；这与厂商手册“值 1 为 10 ms”的描述有一档偏差。
部分轴拒绝读取该参数，但写入仍生效，不能把读失败当成不支持写入。
这批固件已核验的周期配置不能提供 2.5 ms / 400 Hz 主动上报，不能靠提高缓存读取或
ROS 发布频率弥补。该结果仅适用于实测固件，不作为全部 Lite 固件的能力声明。

若以后固件支持 400 Hz 上报，应同时核对控制回复：七轴 400 Hz 位置命令、
每条命令一帧状态回复、400 Hz 独立上报合计 8400 帧/秒，
在 1 Mbps Classic CAN 扩展帧下，未计位填充已超过总线容量。
应避免两路完整状态反馈重复占用带宽，不能直接叠加后宣称控制和反馈均达到 400 Hz。

### 低频控制与高频状态请求

应用按 30–100 Hz 下发位置时，反馈目标仍可独立设为 300 Hz；不能为了反馈而把位置目标
重发到 300 Hz。普通 Type17 查询一次只返回一个参数，七轴角度、速度、电流分别查询
300 Hz 至少需要 12600 帧/秒，未计位填充已经超过 1 Mbps Classic CAN 容量。

2026-12-09 在上述两台 Lite 上验证了一条实验路径：停用主动上报后，重复发送 Type24
关闭上报请求（`01 02 03 04 05 06 00 00`），每次仍返回包含实测角度、速度、力矩的
Type2 整帧状态。这是幂等配置请求的应答，不是通用只读查询指令，也不包含新的位置目标。
小幅运动验证中回传角度随运动变化，而非直接回显目标值。
启动时先确认主动上报已停，再逐轴验证重复请求有新的 Type2 应答。显式调用 `start_polling(PollingPlan(...))` 时，探测不通过会报错。未开启轮询时，SDK 不修改设备原有的主动上报设置。运行中持续未收到 Type2 会记录错误，继续补查。更换固件后须重新核验应答语义。
Lite 逐轴补查：Type2 没有事务编号，SDK 先预留前面主动查询可能产生的应答；只有该轴的控制帧
确认已下发，且还有一个周期内收到的额外完整样本时，才省掉一次查询。没有控制、回包不足或
过期时继续主动查询。一次控制回包最多抵扣一次。


软件停止锁住目标入口，取消尚未开始发送的运动目标；查询与必要保持通信继续。仍使能、反馈完整新鲜且 SDK 未检测到故障时，可调用 `arm.resume()` 恢复新指令接收，不回零、不重新使能、不重放旧目标。位置反馈过期时报告保持未确认；已发出的帧不可撤回，保持使能不等于已经物理停止。

已验证 A7 Lite 固件可用 `arm.start_polling(PollingPlan(joint_state_hz=300))` 关闭主动上报并以 Hz 配置完整反馈目标，配置上限为 500 Hz。高频流式控制与补读共用每轴时隙：设为 500 Hz、应用以 100 Hz 提交位置时，每五个时隙中一个发送位置，另外四个补读。只有实际 Type2 回包才更新位置、速度、力矩。`arm.stop_polling()` 停止查询，主动上报保持关闭。该路径须通过启动探测，实际速率受总线和固件能力限制。

改为自适应补查前，两台 Lite 同时运行的实机对照覆盖了 400 Hz 固定查询 × 30/100 Hz 控制，各 60 秒 × 3 轮。
查询实测约 399.93–400 Hz，完整反馈约 429.92–430 Hz / 499.72–499.98 Hz；
最差窗口 P99 分别约 2.83 ms / 2.37 ms，最大约 5.71 ms / 4.94 ms。
这些数字是在初始化后显式冻结 GC 的主机条件下得到，不代表每周期硬实时或设备内部采样率。
