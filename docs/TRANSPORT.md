# CAN 后端选择

A7、A7lite、P7、H75 默认使用 `CANTransport` 后端。构造函数及 `enable()`、`set_angles()`、运动、状态和 `close()` 的调用方式不变；需要低层后端时可显式选择 dispatcher。

## 从当前源码安装

在 arm 仓库根目录的独立 Python 环境中执行：

```bash
python -m pip install -e '.[kinetix]'
python -m pip check
```

Arm 1.0.1 的两个后端都依赖 `linkerbot-transport[can]>=1.0.1,<2.0.0`，由 pip 解析。新建 arm 对象时才打开 CAN 通道。

ROS2 环境按 [ROS2 接入](ROS2.md) 使用系统兼容的运动学依赖，安装基础 arm，省略 `kinetix` extra。`linkerbot-arm-ros2-sdk` 的节点同样默认使用 `CANTransport`，沿用现有 PP 控制调用；这不增加 ROS2 的 MIT/CSP Topic 或 Service。

## 选择后端

| `LINKERBOT_ARM_TRANSPORT` | 新建 arm 使用的后端 |
| --- | --- |
| 未设置 | `CANTransport`（默认） |
| `cantransport` | `CANTransport`（显式选择） |
| `dispatcher` | 低层 dispatcher |

变量在每次构造时读取，已存在实例不会切换后端。其他值（包括空字符串）会在打开通道前报错；高层连接失败也不会自动回退到 dispatcher。
直接导入 `linkerbot_arm.comm.can.CANMessageDispatcher` 的既有入口仍使用低层实现，不受此变量影响。

## 控制与生命周期

- arm 每个实例独占自己的连接，双臂使用不同 CAN 通道。
- `send()` 仍是非阻塞 FIFO 入队，返回 `None`；保留 2000 个待发帧的容量和A7/A7lite/P7 默认托管 SocketCAN 成功发送后约 0.1 ms 的最小调度间隔，其余型号/后端保留 0.3 ms。此间隔是软件调度策略，不是实时性保证。
- 已进入 Transport 的运动目标、寄存器读取、模式设置、使能/失能、标定和停止命令使用同一个 FIFO，不重排。`emergency_stop()` 保留各型号现有命令及停止语义，详见型号 API。
- A7、A7lite 和 P7 的使能/失能、模式、标定、保存及驱动配置写入等待物理发送回执；成功后才更新使能、速度和增益等缓存。单帧物理失败立即抛 `CANError`，无需等到连续错误阈值；等待上限为每帧 1 秒，超时抛 `TimeoutError`。未开始发送的超时帧会过期，已在发送中的帧无法撤回。回执表示 backend 接受发送，不表示电机执行完成；电机回复仍由现有 relay 等待。
- 寄存器查询和后台轮询/心跳保持非阻塞入队。高频联合反馈下，外部流式位置目标先整组校验，登记后立即返回，由后台按轴时隙发送。整臂 `disable()` 会尝试全部关节后报告首个失败；失败关节的缓存保留原值。多帧操作可能已有部分发送成功，异常不代表整体回滚，调用方须保留可能仍使能的状态并处理后续失能/恢复。
- A7 和 P7 V2 的单电机使能/失能串行完成发送和缓存更新，较早的调用不会覆盖后续生命周期状态；等待时不持有运动目标准入锁。P7 V2 使能失败、超时或中断后继续暂停心跳，即使该使能帧稍后发送成功也不重发旧位置；只有再次显式使能成功后才恢复心跳，并使用当前保持位置或使能等待期间新接纳的目标。暂停心跳不等于物理失能，应按应用流程处理可能仍使能的状态。
- A7 和 P7 使用标准帧精确路由，P7 同时保留 Flash 响应路由。A7lite 从扩展 ID 提取 motor ID，状态位和通信类型仍由原 motor 解码，原始消息不改写。
- 构造失败会回收已创建的高层连接和后台资源。总线故障、连续发送失败或接收队列溢出会停止该后端；溢出不会被当成正常反馈继续运行。
- `close()` 可重复调用，包括故障后再次关闭。后端关闭失败时保留资源引用以便重试；停止软件连接不等于电机急停或失能。

高层路径中的队列满仍抛 `queue.Full`，故障后发送抛 arm `CANError`，正常关闭后发送抛 `RuntimeError`。输入校验、生命周期及超时错误映射到 arm 的 `ValidationError`、`StateError`、`TimeoutError`。

## 电机版本与序列号

在已连接的电机驱动对象上按需读取诊断信息。这些 API 只执行单次查询，不使能电机，不修改驱动参数或保存 Flash。

| 机型／关节 | 电机驱动 API | 返回值 |
| --- | --- | --- |
| A7 七轴、P7 J1–J5（蓝思） | `A7Motor.read_version()` | `firmware_version`、`hardware_version`，均为 `major.minor` 字符串 |
| P7 J6–J7（泉智博） | `MotorV2.read_version()` | 十六进制 `firmware_version`，如 `0xEF260325`；`hardware_version` 为 `None` |
| A7 Lite 七轴（灵足） | `A7liteMotor.read_version()` | `a.b.c.d` 形式的 `firmware_version`；`hardware_version` 为 `None` |
| H75 七轴（苇熠） | `H75Motor.read_serial_number()` | 六字节序列号，编码为 12 位大写十六进制字符串 |

四个方法均接受以秒为单位的 `timeout_s`（默认 1 秒）。无响应抛出 SDK `TimeoutError`；
收到匹配但长度不足的载荷时抛出 `StateError`。这些是单电机 API，不参与周期反馈。

## 统一周期调度

A7 的七关节查询共用一个周期线程；P7 的五个 V1 电机查询和两个 V2 电机心跳也共用
一个线程。A7 Lite 的七轴状态查询也共用一个周期线程。构造不会启动后台轮询；
调用 `start_polling(PollingPlan(...))` 启动，调用 `stop_polling()` 停止。正常查询保留单调时钟固定相位，迟到时跳过错过的周期，不突发补发；不在回包后额外等待一个完整周期。
单寄存器查询保留回复匹配，实际发送完成后才开始计算回复超时。联合帧由接收线程直接更新缓存；即使某次没有回包，下一时隙仍按节拍运行，每个轴最多保留一个待发联合查询。
开启高频联合反馈时，A7、P7、A7 Lite 的流式位置帧和补读共用每轴发送时隙：
某轴该时隙有新位置目标就发位置，否则补读该轴。位置帧只占该轴时隙；只用实际回包更新
反馈和时间戳。A7/P7 V1 用 `0x08`，P7 V2 用 `FF FF FF FF FF FF FF FA` 并保留
空闲看门狗，A7 Lite 用 Type24 查询和 Type2 回包。
400 Hz 的反馈时隙每轴每 2.5 ms 一次，理想的 100 Hz 位置输入占每四次中的一次；
500 Hz 的每轴周期是 2 ms，100 Hz 位置输入时每五次尝试一帧位置、四帧补读。
七个轴按关节顺序错开相位，P7 腕轴和前五轴使用同一个时钟。控制发送次数仍由应用提交节拍和实际发送结果决定。
H75 的位置帧没有完整回包，使用独立的 `0x94` 时隙读取位置、速度、电流，并把各轴位置帧
插到查询间隙。各型号的联合反馈目标由调用方配置。SDK 轨迹规划、PP 点到点和停机保持
沿用原有运动路径。错过的旧目标不会突发补发。
配置周期不等于电机完整反馈率，最终按实际接收统计。
A7/A7lite/P7 的托管 SocketCAN 默认发送间隔为 100 µs，其他型号/后端保持原有节拍。
单个关节超时不阻塞其他任务。

## 按需配置反馈频率

四款机械臂均支持从 `linkerbot_arm` 导入 `PollingPlan`：

```python
from linkerbot_arm import PollingPlan

arm.start_polling(PollingPlan(joint_state_hz=400, temperature_hz=1))
# H75 示例：0x94 已经提供比 50 Hz 更快的电流，不额外查询。
arm.start_polling(PollingPlan(joint_state_hz=400, current_hz=50, temperature_hz=1))
```

- `joint_state_hz` 以每轴为单位配置联合反馈。A7、P7、A7 Lite 的完整状态是位置、速度、力矩；
  H75 是位置、速度、电流。位置控制仍由调用方提交，反馈频率是调度目标。
- `current_hz` 目前仅 H75 支持。联合读的频率足够时复用 `0x94`；否则使用独立 `0x04`。
  A7、P7、A7 Lite 请求此项会报错，力矩不会被当作电流。
- `temperature_hz` 在 A7、P7 前五轴和 H75 单独调度。P7 腕轴复用联合帧，温度目标更高时补发差额的 FA 查询；
  A7 Lite 按两个请求频率中较高者安排 Type2 反馈。一帧自带的字段都可以更新缓存。温度不参与完整状态的新鲜度判定。
- `PollingPlan` 的各项默认为 `0`，表示不请求该项。P7 显式传入全零计划也会安排腕轴空闲保活；
  `stop_polling()` 会同时停掉腕轴保活，建议在使能 P7 前先配置计划。
- 四款型号的配置上限均为 500 Hz。实际反馈率以实测为准。
- 只接受 `PollingPlan`；旧无参、数字和 `intervals={...}` 调用均已移除。
  角度直接取自联合反馈，仍可用 `get_angles()` 只读缓存。无效配置在停掉旧计划前拒绝；
  固件探测失败会报错，不切换查询策略。

## 整组目标与可选时延背压

四款机械臂的 `set_angles()` 都先校验并编码全组目标，再立即返回。
已开始发送的组正常完成；最多保留一个待发组，更新的目标可覆盖它。联合反馈周期不超过
10 ms 时按轴使用现有反馈时隙；低频反馈或未启用轮询时，由发送线程连续派发一组七轴帧。
这两种调度使用相同的覆盖规则。停止运动会取消未发送的位置目标，保留读取和配置。
停止或重配轮询时，随旧时隙安排的目标仍会被取消。

SDK 自有轨迹、停机保持等有序操作仍使用整组 FIFO，空间不足时抛 `queue.Full`。
组内发送若遇总线错误，可能只有部分关节帧发出；`get_motion_health()` 可读取发送结果和帧数。
可设置目标年龄预算（秒）：

```python
arm.set_motion_queue_policy(max_target_age_s=0.02)
arm.set_angles([0.0] * 7)
health = arm.get_motion_health()  # 只读本地状态，不发查询帧
print(health.queue.oldest_pending_age_s, health.queue.pending_fifo)
print(health.queue.rejected_stale, health.queue.expired, health.last_error)
arm.set_motion_queue_policy(max_target_age_s=None)  # 后续提交恢复容量策略
```

- 普通 FIFO 准入时，若队列或正在发送的工作已达预算，新的整组目标抛 arm `TimeoutError`；调用方应处理
  该异常和 `queue.Full`，暂停目标生产或降低提交速率，避免持续积累时延。
- 已接纳、尚未开始发送的普通 FIFO 目标组若超过预算，整组失败且零帧发送。开始后不会因截止时间
  只发一半；物理故障或关闭仍可能中止剩余帧。不使用反馈时隙的 `set_angles()` 同样只在整组
  开始前检查目标年龄；一个排队较久的目标仍可被更新的目标覆盖。使用反馈时隙时，
  预算约束到各轴各自的发送准入，
  若预算一开始就不足以覆盖所有轴的时隙，整组直接拒绝。修改策略不追溯已有目标。
- `last_outcome`、`last_sent_frames`、`last_frame_count`、`last_error` 描述最后一次已接纳的
  目标提交。`set_angles()` 返回 `None` 表示目标已登记；通过健康状态观察异步发送结果。
  `queue.failed`、`queue.expired` 为累计计数，可发现后续提交覆盖之前的失败。
- `pending_fifo` 按帧计数；`pending_latest` 中一个非时隙位置任务代表整组，实际发送进度
  看 `last_sent_frames` 和 `last_frame_count`。
  `accepted/dispatched/failed/expired` 按 FIFO 提交计数；流式排程逐轴提交，普通批次一组记一次。
- 使能、失能、模式、标定、查询和单电机停止/保持命令继续使用普通 FIFO，不受目标年龄
  策略丢弃。P7 心跳仅重发已成功发送的目标，跳过仍在等待或已失败的目标；过期后需
  提交新的有效目标才恢复对应心跳，SDK 不自动重新使能或重放过期动作。

以上保证适用于内置的两个 arm 后端。自行替换底层 dispatcher 的集成需自行提供批次准入能力；配置与生命周期保留其原 `send(message)` 合约，SDK 无法确认自定义异步队列的物理结果。

## 故障恢复与回退

当前不自动调用 transport 的 `recover()`。仅重新打开 CAN 无法恢复电机使能、控制模式及缓存状态；出现故障后，应停止应用的目标发送，关闭旧 arm，再构造新 arm 并按应用流程检查状态、配置模式和使能。未发送的旧队列不会重放。

回退时先关闭当前 arm，再在启动应用的环境显式选择 dispatcher 并创建新实例：

```bash
export LINKERBOT_ARM_TRANSPORT=dispatcher
```

恢复默认高层后端时，先关闭当前 arm，再取消变量并重新启动应用：

```bash
unset LINKERBOT_ARM_TRANSPORT
# 也可以显式设置：export LINKERBOT_ARM_TRANSPORT=cantransport
```

## 验证边界

后端选择、协议收发与资源生命周期由本地和 virtual/vcan 回归覆盖；设备端延迟、反馈、停止及动作效果仍需在相应设备上验证，软件回归不能代替实机结果。当前支持范围不包含臂手共用通道、CAN/CAN FD 混接或自动恢复运动。

## 初始化失败与关闭

默认 CANTransport 和显式 dispatcher 都会在 arm 初始化失败时停止轮询并释放连接。
正常 `close()` 仍返回 `None`，重复关闭已释放的对象不会再次操作总线；总线故障后也应调用
`close()` 完成资源释放。`close()` 本身不等同于电机失能，按应用需要先调用 `disable()`。

A7/A7lite/P7 关闭开始后拒绝新运动和受保护的外部目标，但保持 CAN 和轮询可用，
先等待已有运动 worker 完成规划、发送和参数恢复，再停止轮询并关闭后端。
取消事件置位不代表 worker 已退出；不能在该 worker 内调用 `close()`，否则抛 `StateError`。
关闭不会强行中断 IK 求解或外部阻塞回调，应用要求立即停止时应先调用停止或失能操作。
等待期间的中断会取消运动；即使再次收到 `KeyboardInterrupt` 或 `SystemExit`，
A7/A7lite/P7/H75 也会先等 worker 清理结束，再关闭通信并传播最初的异常。

**异常行为修正：** 物理关闭失败不再被静默吞掉，会报告 `CANError`（线程退出异常等保留其
对应异常）；资源保留供再次 `close()`。不要将控制停止与资源释放完成视为同一状态。
`with arm:` 的业务代码与清理同时失败时，保留业务异常并记录清理错误，之后仍可显式重试关闭。
构造回滚的清理失败也会记录；强制结束进程不能由 Python 清理逻辑保证释放。

## 读取预算与回复校验

同命令读取共享唯一 relay，并串行取得请求所有权。`timeout_s` 从调用入口按单调时间计时，
覆盖锁等待及剩余回包等待；零超时仍可接纳同步发送回调中的回复，锁不可用时立即失败。
发送回调须迅速返回，预算不能打断自定义阻塞发送。协议没有请求序号，迟到的同命令回复仍无法区分。
A7 回复必须为对应 ID 的标准数据帧，DLC 与长度一致；短回复、回显、错误/远程/FD 帧和非有限浮点值不会完成有效读取。

## H75 接入

H75 使用标准 CAN ID 路由，IQ24 协议由独立 H75Motor 编解码；不使用 A7 的浮点编码。
七关节共用轮询线程和逐轴流式调度，沿用有界发现、回复匹配、关闭重试和运动取消。
抱闸、CSP 和电流单位等型号差异见 [H75 reference](zh/src/reference/h75/README.md)。

## 共用高频接收与调度

A7、A7 Lite、P7、H75 共用的周期调度器通过独立事件接收通知，CAN 接收线程不等待
查询扫描持有的任务锁；逐任务重新读取单调时钟，保留周期相位，跳过错过的时隙。
停止、重配置仍等待正在执行的任务完成，关闭仍确认线程退出。

默认 CANTransport 后端使用不可变订阅快照，接收线程不再等待发送入队锁，也不为
每帧重新复制回调元组。订阅变更仍串行处理；已取得旧快照的当前帧仍可能调用取消前
的回调，与原约定相同。接收时刻继续取进入 transport 时的单调时间，不因处理延迟刷新。

H75 的联合查询保留实际发送回执，超出当前周期的待发查询不重复入队。
H75 保留原 IQ24 编码、电流单位和公开接口。
H75 的 SocketCAN 发送间隔为 200 µs（原 300 µs），其他后端沿用 300 µs；
`0x94` 联合查询和温度的目标频率由 `PollingPlan` 显式配置，独立寄存器查询按轴错开相位。
见 [H75 状态读取](zh/src/reference/h75/state.md)。
这些改动不改变 ROS 话题、消息字段、发布频率默认值，也不新增 ROS H75 支持。

软件测频不代表物理带宽验收；逐字段查询与完整状态回包的带宽要求不同，不能对全部
型号统一承诺 400 Hz。GC、线程调度、USB/CAN 适配器和固件回包都可能贡献尾延迟。
基准及对比方式见 [benchmarks](../benchmarks/README.md)。

## Software stop and selective cancellation

A7/A7 Lite/P7 stop admission is latched until explicit recovery. Stop cancels unstarted motion receipts within the original FIFO, preserving reads/configuration order; claimed batches drain before measured hold targets. Failures remain observable and do not deliberately disable motors. Stale positions cannot confirm a current-position hold. Required P7 watchdog holds use the replaced hold target only.

`resume()` requires complete fresh feedback and known enabled/fault-free motor state. It never enables disabled motors, homes, or replays cancelled targets. Resume uses cached state and sends no drive commands. Supply a new target after resume. Requires paired transport source supporting `cancel_endpoint(..., receipts=...)`.

With `arm.start_polling(PollingPlan(joint_state_hz=300))`, Lite disables unsolicited reports and targets 300 Hz complete Type2 state. The requested state rate also caps active Type24 report-OFF requests when no higher temperature rate is requested (maximum configuration: 500 Hz). A phased position write replaces only its own joint query. Missing Type2 replies do not create samples; following slots keep querying. For other position writes, reply credit requires an extra fresh Type2 sample beyond those owed to recent queries. Late ticks are skipped, and unsent queries do not accumulate. `stop_polling()` leaves unsolicited reports disabled after a report-OFF probe. The parameter bound is not a hardware throughput promise. Applications may deliberately use `gc.collect(); gc.freeze()` after initialization to reduce full-heap pauses, then unfreeze at shutdown and assess retained cyclic objects. SDK imports never change process-wide GC policy.
