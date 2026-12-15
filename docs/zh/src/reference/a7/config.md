# 参数配置

## 速度与加速度限制

设置 7 个关节的速度和加速度限制。

```python
from linkerbot_arm import A7

with A7(side="left", interface_name="can0") as arm:
    arm.enable()
    # 将所有关节速度限制设为 1.0 rad/s
    arm.set_velocities([1.0] * 7)
    # 分别设置各关节加速度限制
    arm.set_accelerations([10.0, 9.0, 8.0, 7.0, 6.0, 5.0, 4.0])
    # 单独设置减速度，不改变上面的加速度
    arm.set_decelerations([5.0] * 7)
```

| 方法                               | 参数                           | 范围        | 说明                              |
| ---------------------------------- | ------------------------------ | ----------- | --------------------------------- |
| `set_velocities(velocities)`       | 7 个关节的速度上限（rad/s）    | [0.0, 50.0] | 默认 0.5                          |
| `set_accelerations(accelerations)` | 7 个关节的加速度上限（rad/s²） | [1.0, 50.0] | 默认 10.0，同时设置加速度和减速度 |

`set_decelerations(decelerations: list[float]) -> None` 与旧 SDK 保持相同调用方式：
按七轴顺序传入减速度上限，单位 rad/s²，范围 `[1.0, 50.0]`。
全部值先校验，再逐轴写入驱动减速度寄存器；不修改速度或加速度。
后续调用 `set_accelerations()` 会再次同时设置加速度和减速度，包括运动方法临时调整参数的情况；
该接口不增加独立的主机轨迹减速度规划。

**异常**：`ValueError`（列表长度不是 7），`ValidationError`（值越界或为 NaN/无穷）。
通信失败向调用方传播；逐轴配置无法回滚已经成功写入的关节，不应把校验完整性理解为硬件原子事务。

## PID 参数设置

设置 7 个关节的 PID 参数。

```python
from linkerbot_arm import A7

with A7(side="left", interface_name="can0") as arm:
    arm.set_position_kps([100.0] * 7)
    arm.set_velocity_kps([0.5] * 7)
    arm.set_velocity_kis([0.01] * 7)
```

| 方法                    | 参数                 | 说明           |
| ----------------------- | -------------------- | -------------- |
| `set_position_kps(kps)` | 7 个关节的位置 Kp 值 | 位置环比例增益 |
| `set_velocity_kps(kps)` | 7 个关节的速度 Kp 值 | 速度环比例增益 |
| `set_velocity_kis(kis)` | 7 个关节的速度 Ki 值 | 速度环积分增益 |

### 参数速查

| 参数类型              | 默认值      | 范围               |
| --------------------- | ----------- | ------------------ |
| 速度限制              | 0.5 rad/s   | [0.0, 50.0] rad/s  |
| 加速度限制            | 10.0 rad/s² | [1.0, 50.0] rad/s² |
| `move_l` 最大平移速度 | 0.05 m/s    | (0, 0.4] m/s       |
| `move_l` 最大角速度   | 0.3 rad/s   | (0, 3.0] rad/s     |
| `move_l` 平移加速度   | 0.1 m/s²    | (0, 1.0] m/s²      |
| `move_l` 角加速度     | 0.1 rad/s²  | (0, 1.0] rad/s²    |

## 示例

### 设置 PID 参数和速度与加速度限制后运动

```python
from linkerbot_arm import A7

with A7(side="left", interface_name="can0") as arm:
    arm.set_position_kps([80.0] * 7)
    arm.set_velocity_kps([0.4] * 7)
    arm.set_velocity_kis([0.008] * 7)
    arm.enable()
    arm.set_velocities([1.0] * 7)
    arm.set_accelerations([10.0] * 7)
    arm.home(blocking=True)
    arm.move_j([0.0, 0.0, 0.0, 1.57, 0.0, 0.0, 0.0], blocking=True)
```

## 参数持久化

调用 `save_params()` 将当前 PID、速度、加速度等参数写入电机闪存，断电后仍然生效。

```python
from linkerbot_arm import A7

with A7(side="left", interface_name="can0") as arm:
    arm.set_position_kps([80.0] * 7)
    arm.set_velocity_kps([0.4] * 7)
    arm.save_params()  # 保存到闪存
```

> **注意**：每次写入耗时约 1 ms，避免在实时控制循环中调用。
