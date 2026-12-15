# 运动控制

`set_angles(q)` 提交一组七轴弧度目标，不生成 SDK 轨迹。规划运动执行中或停止锁存时拒绝外部目标。
`move_j(q)` 给关节终点；`move_p(pose)` 对末端终点求逆解，路径不保证直线；`move_l(pose)` 规划末端直线路径。

运动完成仍按 SDK 的时长估算或主机轨迹提交进度判断，**不是电机实际到位确认**。
A7（含 P7 前五关节）初始化时从 `0x1C` 读取轨迹速度，`get_velocities()` 仍返回实测速度。
`move_j()` / `move_p()` 对非零位移要求有效的正速度与加速度；参数为零、缺失或非有限值时，
在提交目标前抛出 `StateError`。可先调用 `set_velocities()` 和 `set_accelerations()` 设置参数。
未发生位移的关节不要求正速度。

`move_p()` 的 IK 求解也纳入运动所有权；求解期间 `is_moving()` 为 `True`，停止或失能后不再提交该次目标。

`move_l()` 会先完成整段规划并校验全部关节目标，再临时调整参数和发送路点。
规划失败不修改电机参数或提交部分轨迹；执行期间每次提交完成后至少等待 10 ms 再提交下一点。
发送变慢或调度晚醒会延长执行时间，路点保持顺序，不追赶补发、不自动丢点。
规划、发送和参数恢复期间 `is_moving()` 保持 True；停止可取消后续目标，规划器返回前仍保留忙状态。
已进入 CAN FIFO 的帧不会撤销，通信排队和机械跟踪误差仍需结合反馈判断。

失败或取消会尝试恢复原速度和加速度；一类参数恢复失败仍尝试另一类，失败写入日志并向调用方报告。
若运动操作本身也失败，保留原始异常，恢复错误记录在日志中。恢复调用成功表示 SDK 接受参数，
不保证所有电机已经执行；无法恢复时应检查通信及参数后再运动。

`close()` 等待运动 worker 完成参数恢复，再停止轮询和关闭 CAN。关闭开始后拒绝新运动，
不能从运动 worker 内调用 `close()`；按应用需要在关闭前显式停止或失能。

## 回零

将所有关节移动到零位。

```python
from linkerbot_arm import A7, PollingPlan

with A7(side="left", interface_name="can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=300, temperature_hz=1))
    arm.enable()
    arm.home()  # 阻塞模式
    arm.home(blocking=False)  # 非阻塞模式
```

**参数：**

- `blocking`: 是否阻塞等待运动完成，默认 `True`。

## move_j

通过发送每个关节的目标角度，控制机械臂运动。

```python
from linkerbot_arm import A7, PollingPlan

with A7(side="left", interface_name="can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=300, temperature_hz=1))
    arm.enable()
    arm.move_j([0.0, 0.0, 0.0, 1.57, 0.0, 0.0, 0.0])
```

**参数：**

- `target_joints`: 7 个关节的目标角度（rad），类型 `list[float]`
- `blocking`: 是否阻塞直到运动完成，默认 `True`，类型 `bool`

**异常：**

- `StateError`: 机械臂运动中再次调用时
- `ValidationError`: 目标角度超出关节限位时

## move_p

通过发送机械臂 TCP 6D 位姿（x, y, z, rx, ry, rz），控制机械臂运动。通过逆运动学求解目标关节角度后执行关节运动，末端路径**不保证**为直线。

```python
from linkerbot_arm import A7, Pose, PollingPlan

with A7(side="left", interface_name="can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=300, temperature_hz=1))
    arm.enable()
    target = Pose(x=0.0, y=0.33, z=-0.25, rx=1.85, ry=0.0, rz=-1.57)
    arm.move_p(target)
```

**参数：**

- `target_pose`: 目标 TCP 位姿，类型 `linkerbot_arm.arm.Pose`
- `current_angles`: IK 初始猜测关节角度，类型 `list[float] | None`，`None` 时从电机读取，
- `blocking`: 是否阻塞直到运动完成，类型 `bool`，默认 `True`，

**异常：**

- `StateError`: 机械臂运动中再次调用时
- `RuntimeError`: IK 求解失败时

## move_l

通过发送机械臂 TCP 6D 位姿（x, y, z, rx, ry, rz），控制机械臂**直线**运动。末端沿笛卡尔空间直线运动，位置使用梯形速度规划，姿态使用球面线性插值（Slerp）。`move_l` 始终阻塞到主机轨迹提交及参数恢复结束，无 `blocking` 参数。

```python
from linkerbot_arm import A7, Pose, PollingPlan

with A7(side="left", interface_name="can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=300, temperature_hz=1))
    arm.enable()
    target = Pose(x=0.0, y=0.33, z=-0.25, rx=1.85, ry=0.0, rz=-1.57)
    arm.move_l(target)
```

**参数：**

- `target_pose`: 目标 TCP 位姿，类型 `Pose`
- `max_velocity`: TCP 线性运动梯形速度规划的最大速度（m/s），默认 `0.05`，范围 `(0, 0.4]`
- `max_angular_velocity`: TCP 旋转运动梯形速度规划的最大角速度（rad/s），默认 `0.3`，范围 `(0, 3.0]`
- `acceleration`: TCP 线性运动梯形速度规划的最大加速度（m/s²），默认 `0.1`，范围 `(0, 1.0]`
- `angular_acceleration`: TCP 旋转运动梯形速度规划的最大角加速度（rad/s²），默认 `0.1`，范围 `(0, 1.0]`
- `current_pose`: 起始 TCP 位姿，`None` 时由 `current_angles` 或电机读取计算，类型 `Pose | None`
- `current_angles`: 起始关节角度，`None` 时从电机读取，类型 `list[float] | None`

**异常：**

- `StateError`: 机械臂运动中再次调用时
- `ValidationError`: 参数超出范围时
- `RuntimeError`: 路径点 IK 求解失败时

## 运动状态检测

返回机械臂当前是否处于运动状态。

```python
if arm.is_moving():
    print("正在运动中...")
```

**返回值：**

- `bool`: 是否在运动中

## 等待运动完成

阻塞当前线程，直到估算等待或主机轨迹执行结束；取消也会解除等待。通常配合 `blocking=False` 使用。

```python
arm.move_j([0.0, 0.0, 0.0, 1.57, 0.0, 0.0, 0.0], blocking=False)
# ... 执行其他操作 ...
arm.wait_motion_done()  # 等待运动结束
```

## 示例

### 非阻塞运动与等待

```python
from linkerbot_arm import A7, Pose, PollingPlan

with A7(side="left", interface_name="can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=300, temperature_hz=1))
    arm.enable()
    arm.home()

    # 设置速度和加速度
    arm.set_velocities([1.0] * 7)
    arm.set_accelerations([10.0] * 7)

    # 非阻塞 move_j：发送后立即返回，可执行其他操作
    arm.move_j([0.0, 0.0, 0.0, 1.57, 0.0, 0.0, 0.0], blocking=False)
    print("move_j 已发送，正在运动中...")
    arm.wait_motion_done()  # 等待运动完成

    # 阻塞 move_p：调用直接等到运动完成，无需 wait_motion_done
    target = Pose(x=0.0, y=0.33, z=-0.25, rx=1.85, ry=0.0, rz=-1.57)
    arm.move_p(target)

    # move_l 始终阻塞
    target = Pose(x=0.1, y=0.33, z=-0.2, rx=1.85, ry=0.0, rz=-1.57)
    arm.move_l(target)

    arm.home()
```
