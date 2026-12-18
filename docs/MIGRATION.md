# 从旧 SDK 迁移

`linkerbot-arm` 0.6.x 使用 `linkerbot_arm` 命名空间。该发行包不提供旧 `linkerbot.*`
导入路径，升级应用时需要更新导入。

## 导入映射

| 旧导入 | 当前导入 |
| --- | --- |
| `from linkerbot import A7, A7lite, P7, Pose, ControlMode` | `from linkerbot_arm import A7, A7lite, P7, Pose, ControlMode` |
| `from linkerbot.arm import State, WayPoint` | `from linkerbot_arm.arm import State, WayPoint` |
| `from linkerbot.arm.a7.motor import A7Motor, SensorType` | `from linkerbot_arm.arm.a7.motor import A7Motor, SensorType` |
| `from linkerbot.arm.p7.motor_v2 import MotorV2` | `from linkerbot_arm.arm.p7.motor_v2 import MotorV2` |
| `from linkerbot.arm.kinetix import ArmKinetix` | `from linkerbot_arm.arm.kinetix import ArmKinetix` |
| `from linkerbot.comm import CANMessageDispatcher` | `from linkerbot_arm.comm import CANMessageDispatcher` |
| `from linkerbot.exceptions import StateError` | `from linkerbot_arm.exceptions import StateError` |

arm 构造参数保持兼容；运动接口仍包括 `_set_angles()` 和 `_motors`。
底层 dispatcher 的 `send()` 仍返回 `None`，队列满仍抛出 `queue.Full`，
总线故障后的发送仍抛出 arm 的 `CANError`。

## 显式配置后台轮询

四款机械臂构造时只执行一次性初始化。需要持续刷新角度、速度和力矩（H75 为电流）时，在读取或运动前配置：

```python
from linkerbot_arm import PollingPlan

arm.start_polling(PollingPlan(joint_state_hz=300, temperature_hz=1))
```

无参、数字和 `intervals={...}` 入口已移除。把角度、速度、力矩的独立周期换成一个
`joint_state_hz`，需要温度时另设 `temperature_hz`。H75 的旧 2 秒温度建议值可写为
`temperature_hz=0.5`。P7 应先启动计划再使能，`stop_polling()` 同时停腕轴保活。

## 安装

按照[安装指南](INSTALLATION.md)在独立环境安装 SDK 和当前 transport 源码。
确认应用加载当前命名空间：

```bash
python -c "import linkerbot_arm; from linkerbot_arm import A7, A7lite, P7; print(linkerbot_arm.__file__)"
```

仅安装新发行包不会重定向应用已有的 `import linkerbot`。
需要灵巧手的应用仍须保留自己的 hand SDK 依赖；arm 包不包含手部驱动。

CAN FD 兼容层的关闭由 transport 管理。厂商驱动关闭失败仍抛出 arm 的 `CANError`，
SocketCAN 关闭失败记录警告；资源保留到实际释放成功，可再次调用 `close()` 重试。
关闭开始后拒绝继续收发，SocketCAN 关闭不会将共享 CAN 接口设为 down。

## ROS2 应用

检查所用 ROS2 版本的适配器导入。仍使用 `from linkerbot import ...` 的适配器需要旧 SDK，
不能只替换安装包就切换到 `linkerbot_arm`。支持新命名空间的接入方式和环境要求见 [ROS2 接入](ROS2.md)。

## 运动与停止行为

调用签名保留，但以下行为已调整，集成需同步调用方式：

- A7/A7lite/P7 的 `move_p()` 在 IK 求解期间保持 busy。停止或失能后，即使求解返回也不提交该次目标；
  不会强行中断求解器，关闭会等待它退出及参数恢复结束。
- A7lite `emergency_stop()` 不再等待约两秒后自动恢复速度，而是持续锁存。
  PP/CSP 保持零速并替换旧位置目标，MIT 当前位置保持使用至少 `kp=20`、`kd=1`。
  外部目标与普通运动被拒绝；只有显式 `resume()` 释放停止锁。
  停止期间设置速度会保存待恢复配置，参数清理不会解除停止。单轴保持失败时尽力失能该轴，继续处理其他轴并报告错误。
- P7 `move_p()` 与 `move_j()` 都发送同步的关节梯形/三角形轨迹；`blocking=False` 仍完成整段路点发送，
  只省略末次等待。需要应用线程隔离时由调用方安排，不应据此将它当作后台启动接口。
  路点在真实提交间隔下仍须满足原速度、加速度配置；调度停顿时可延长等待，不裁剪或跳过路点。
- P7 外部 `_set_angles()` 按配置的速度/加速度自动限幅。首周期发送反馈保持目标，后续周期逐步趋向目标；
  单条指令不会自动执行到终点。限幅使用两次接纳之间的实际时间间隔；设置 profile 或停止后重新播种。
  SDK 自有轨迹不再叠加这一限幅；`move_l()` 的笛卡尔参数不保证奇异点附近的关节速度上限。
- A7/A7lite/P7 `close()` 在运动 worker 和参数恢复结束后才停止轮询、关闭 CAN。
  关闭期间拒绝新运动，不允许 worker 内关闭；必要时先停止或失能，`close()` 不自动失能。
  取消后的清理等待可延后连续中断，完成后再传播最初的异常；H75 复用同一保护。
- 限位设置完整验证后一次替换，getter 返回副本；修改返回列表不再修改内部限位。
  `ArmKinetix.plan_move_l()` 对间隔、速度、加速度及位姿提前拒绝非有限/非法值，保留合法零位移。
- A7（含 P7 前五轴）读取拒绝回显、短回复、错误/FD/远程/扩展帧及非有限值。
  读取 timeout 覆盖等待同命令请求锁和回包的总预算；自定义发送回调仍须及时返回。

主机轨迹和保持帧不证明电机实际到位或负载下停止效果，相关运动变化仍需对应型号实机验收。

## 回滚

### P7 的 PTM 控制

1.0.1 构造 P7 时可能自动写入第 6、7 关节的 PTM 模式及电流环增益。
本分支保留原有位置参数，新增仅关键字参数 `configure_v2_ptm=False`。默认核对两项配置，
遇到不匹配时抛出 `StateError`，不会自动修复。请检查服务进程中现有的
`LINKERBOT_P7_V2_CURRENT_LOOP_PATCH`，显式开启时仍会授权增益写入。
维护流程需要迁移模式时使用 `configure_v2_ptm=True`，需要更新增益时另行指定
`apply_v2_current_loop_patch=True`。升级不会自动回滚之前的写入。

V2 位置环初始值为 Kp=15、Kd=4，速度前馈默认为零。
`set_velocity_kps()` / `set_velocity_kis()` 对这两个关节无操作，
`set_velocities()` 只更新其主机规划速度缓存。旧 Servo 参数不能直接作为 PTM 调参依据。

使用底层 `MotorV2` 时，应在发送 PTM 目标或启动心跳前调用 `ensure_ptm_mode()`，
并停止其他控制发送；正常使用 `P7` 时构造流程已完成此步骤。
内部编码 helper `_build_servo_frame()` 已替换为 `_build_ptm_frame()`，
集成应使用 `set_angle()` 或整臂 `_set_angles()` 提交目标。

仅回退 Python 包不会恢复电机 Flash 控制模式。回退到 Servo 驱动前，需要按电机配置流程
恢复与旧驱动匹配的模式；不要向 PTM 模式的电机发送旧 Servo 帧。
完整参数和持久化限制见 [P7 参数配置](zh/src/reference/p7/config.md)。

### 应用环境

保留原应用环境及对应 SDK 版本。回滚时恢复应用导入代码和原环境的依赖组合，
避免仅回退包版本却保留新命名空间导入。
