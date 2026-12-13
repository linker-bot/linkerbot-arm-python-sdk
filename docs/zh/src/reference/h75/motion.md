# 运动控制

运动示例需先核对机械零位、工具、安装姿态与运动空间。参数示例不作为所有负载下的运行推荐值。

## 回零与点位运动

每次连接后显式设置速度和加减速度。SDK 不使用实测速度替代驱动规划参数。

```python
from linkerbot_arm import H75

with H75("left", "can0") as arm:
    arm.set_velocities([0.1] * 7)
    arm.set_accelerations([0.15] * 7)
    arm.enable()  # 默认 PP
    try:
        arm.home()
    finally:
        arm.disable()
```

| 方法 | 参数 | 行为 |
| --- | --- | --- |
| `home(*, blocking=True)` | `blocking: bool` | 相当于 `move_j([0.0] * 7)` |
| `move_j(target_joints, *, blocking=True, max_velocity=None, acceleration=None, deceleration=None)` | 7 个关节 rad | PP：一次性提交七轴目标；CSP：主机规划同步关节轨迹并逐点发送 |
| `move_p(target_pose, *, current_angles=None, blocking=True, max_velocity=None, acceleration=None, deceleration=None)` | `Pose`；可选 IK 初值为 7 个 rad | 求 IK 后提交点位目标，TCP 路径不保证直线 |

三种方法均支持 PP / CSP，不自动切换模式。`move_p()` 从 IK 开始保持忙状态；规划期间的急停或失能会取消该次目标，IK 返回后不会继续提交。
PP 保持原有驱动规划行为，速度与加减速度通过 `set_velocities()` / `set_accelerations()` / `set_decelerations()` 设置；传入 CSP 专用行内参数会被拒绝。
PP 的 `blocking=False` 在目标提交后返回；CSP 的 `blocking=False` 在取得运动所有权后返回，由后台线程完成规划和发送。
可用 `is_moving()` 查询忙状态，并用 `wait_motion_done()` 等待 CSP 工作线程清理及获取后台异常。PP 计时采用较小的加速/减速值估算梯形轨迹，实际驱动为 S 曲线；SDK 完成不等于硬件反馈确认到位。

目标长度不是 7 时抛出 `ValueError`；非有限值、编码溢出或超出模型角度限位时抛出 `ValidationError`。
规划速度/减速度未知、非零位移对应的参数不为正，或已有 SDK 运动进行中时抛出 `StateError`。

## CSP 流式控制

```python
from linkerbot_arm import H75, ControlMode

with H75("left", "can0") as arm:
    arm.disable()
    arm.set_control_mode(ControlMode.CSP)
    # 使能前将目标预置为当前实机位置，核对反馈新鲜且零位正确。
    arm._set_angles(arm.get_angles())
    arm.enable()
    try:
        # 仅展示一次目标提交。连续运动需由调用方提供连续、受限的轨迹。
        arm._set_angles(arm.get_angles())
    finally:
        arm.disable()
```

`_set_angles(angles, *, check_limits=True)` 不插值、不计算速度或加速度限制。
CSP 中 `set_velocities()` / `set_accelerations()` 配置的是 PP 参数，不能保证流式目标限速。
低层直接位置流仍由调用方负责相邻目标变化和发送周期。

CSP `move_j()` / `move_p()` 则由主机按七轴共同进度规划静止到静止的梯形 / 三角形轨迹，按至少 10 ms 周期发送位置，各轴同步启停；短行程自动降低峰值速度，支持独立减速度。`move_p()` 先求终点逆解再执行关节轨迹，中间 TCP 路径不保证直线。

执行时按实际目标提交间隔复核速度、加速度和独立减速度；调度停顿后需要时继续等待，不跳点追赶，不独立裁剪关节路径。内置 CAN 后端每批七轴目标送达后才继续下一点，避免总线阻塞后积压目标集中发送；等待可被停止或失能取消，送达失败会传播，最后一批尚未送达时保持忙状态。自定义后端沿用同步发送契约。

轨迹从最后接受的位置目标连续衔接，避免反馈滞后导致重复运动或首点回跳；该缓存须在使能前与实机位置对齐，失能后手动移动或重新上电时应重新预置。`current_angles` 仍只是 MoveP 的逆解初值。异步调用固定本次位姿及关节参数；主机轨迹执行中（PP / CSP）拒绝其他线程直接覆盖位置，急停仍可使用。上述约束针对主机指令，不代表电机实测速度或反馈确认到位。

```python
# CSP 参数均为关节 rad/s、rad/s²；支持标量或七轴列表。
# 行内参数不读写 PP 寄存器，也不需要预先设置 PP 规划参数。
arm.move_j(target_joints, max_velocity=0.05, acceleration=0.1)
arm.move_p(target_pose, max_velocity=0.05, acceleration=0.1, deceleration=0.08)
arm.move_j(target_joints, max_velocity=0.05, acceleration=0.1, blocking=False)
arm.wait_motion_done()  # 包括异步规划 / 发送异常
```

行内参数省略时读取此前已配置的控制参数缓存；未知时拒绝运动，不猜测默认速度。显式给出 `acceleration` 而省略 `deceleration` 时使用相同加减速度。参数须为有限正数且不超过对应电机配置范围，目标及参数校验通过后才下发首点。关节轨迹不改写 PP 参数，通信或调度延迟只延长执行，不追赶补发。切换模式仍需先 `disable()`、`set_control_mode(...)`、再手动 `enable()`。

七轴目标先完整编码再整组入队。入队或编码失败不改变目标缓存；队列接受不代表物理送达。
需要队列年龄限制时可用 `set_motion_queue_policy(max_target_age_s=...)`，
通过 `get_motion_health()` 读取零 I/O 队列诊断，详见 [CAN 接口](../can.md)。

## move_l 直线运动

`move_l()` 支持 PP 和 CSP，始终同步执行，无 `blocking` 参数。
先完成全部规划和关节目标校验，再按至少 10 ms 的提交间隔发送路点。
内置 CAN 后端等待每批七轴路点送达后才发送下一批，避免积压后集中下发。启用关节约束时，也按实际提交间隔复核并统一延长等待；不跳点、不独立裁剪关节。
PP 保留用户通过 `set_velocities()`、`set_accelerations()`、`set_decelerations()` 配置的驱动参数，
不再临时提高到编码上限。SDK 校验整条轨迹的关节速度、加速度和独立减速度，必要时统一延长
直线的时间并重新采样；不会对各关节独立裁剪而改变 TCP 路径。
PP 必须已配置有效的三个关节参数；可选行内关节上限与驱动缓存逐轴取较小值，只限制主机规划。
CSP 可通过行内参数应用同样的关节约束，不读写 PP 寄存器；为兼容现有调用，不提供任何行内
关节参数时仍只使用 TCP 规划参数。
H75 MoveL 对轨迹点使用更严格的 IK 精度，避免低速相邻 TCP 位移小于常规 0.1 mm 容差时出现
“角度不变后突然补跳”；普通 MoveP 终点逆解默认精度不变。关节限速无法满足时先拒绝规划，不提交部分目标。时间调整最多重算 8 次，
单条完整规划容量为 100000 个路点；超出时拒绝请求，避免不连续逆解导致重算分配无限增长。

```python
angles = arm.get_angles()
start = arm.forward_kinematics(angles)
target = start.model_copy(update={"x": start.x + 0.01})
arm.move_l(target, current_angles=angles, current_pose=start)
```

| 参数 | 默认值 | 说明/范围 |
| --- | --- | --- |
| `target_pose` | 必填 | 当前世界坐标系中的 TCP `Pose`，m、rad |
| `max_velocity` | 0.05 | TCP 平移速度，(0, 0.4] m/s |
| `max_angular_velocity` | 0.3 | TCP 角速度，(0, 3.0] rad/s |
| `acceleration` | 0.1 | TCP 平移加速度，(0, 1.0] m/s² |
| `angular_acceleration` | 0.1 | TCP 角加速度，(0, 1.0] rad/s² |
| `current_angles` | `None` | 起始角度；省略时取缓存 |
| `current_pose` | `None` | 提供时须同时给出角度；与 FK 不一致时警告并使用 FK |
| `joint_max_velocity` | `None` | 主机关节速度上限，标量或七轴列表，rad/s；PP 缺省读取驱动缓存 |
| `joint_acceleration` | `None` | 主机关节加速度上限，rad/s²；显式提供时缺省减速度与其相同 |
| `joint_deceleration` | `None` | 独立关节减速度上限，rad/s² |

```python
arm.move_l(target, joint_max_velocity=0.05, joint_acceleration=0.1,
           joint_deceleration=0.08)
plan = arm.get_last_move_l_plan()  # 零 I/O、返回独立快照；尚无已接受规划时为 None
```

`get_last_move_l_plan()` 提供 `duration_s`（名义发送时间）、`time_scale`（统一时间倍率）、
`requested_velocity` / `planned_velocity`（设定线速度上限 / 规划峰值，m/s）、
`planned_angular_velocity`（rad/s）、`waypoints`、三组七轴峰值 `peak_joint_velocity` /
`peak_joint_acceleration` / `peak_joint_deceleration`（rad/s、rad/s²）和 `joint_limits_applied`。
规划时清除上次结果，通过全部校验后才发布新结果。峰值基于名义 10 ms 指令采样，
时间不含规划、CAN 调度延迟和实物到位等待，不等于实测机械性能。上述约束基于主机提交时序；CAN 批内发送和物理执行存在延迟，不能作为电机实测速率保证。PP 固件对连续目标的响应仍需实机验证。

规划失败不改动驱动参数或提交部分目标。不可达目标可能抛出 `RuntimeError`，
输入错误使用 `ValueError` / `ValidationError`，未知参数或忙状态使用 `StateError`。

## 取消与失败

`disable()`、`emergency_stop()` 可取消后续提交；已进入 CAN FIFO 的指令无法撤销。
急停保持目标仍以七轴整组提交，但不使用普通目标的年龄淘汰规则；队列满或发送失败仍须处理，不能把软件急停视为硬件立即停机保证。
`home_cancellable(cancel_event)` 在事件置位后结束等待，但仍需调用方决定停止或失能。
流式规划和发送期间保持忙状态，延迟会拉长运行时间，不追赶补发。

H75 MoveL 不写入或恢复驱动规划参数；发送失败保留原始异常。
编码、入队与通信异常会传播给调用方；失能和关闭失败也必须检查，不能视为机械状态已安全到位。
