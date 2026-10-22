# 运行事件与控制周期记录

双轴云台与三摩擦轮分别维护一份 RAM 历史。控制/IMU 任务只记录状态快照，USB 诊断负责显示；记录器不会发送 CAN、清故障或更改运行权限。
当前双轴已接入 `GimbalTask → DualRuntimeStep → DualGimbalStep`，角度/角速度环、轨迹、前馈及重力补偿见[双轴运行说明](../../docs/gimbal/README.md)。

## 查询事件

USB 发送 `events` 可读最近 32 条首次观测/变化。先发 `stream off` 有助于避免周期报告占用输出；BUSY 时等当前报告排空后再查询。
查询不会清除记录。容量满后覆盖最旧项并增加 `overwritten`；断电/复位丢失历史。

下面是格式示例，不是实机日志：

```text
[event] seq=21 t_ms=2500 key=dual.fault kind=CHANGE previous=0x0 value=0x2
[event] seq=22 t_ms=2500 key=dual.enable kind=CHANGE previous=0x3 value=0x0
```

它表示软件观察到遥控故障位和双轴授权撤销。顺序是记录顺序，不能证明实际硬件异常的因果先后。
INITIAL 的 previous=0 不代表此前无故障。相同值不重复记录，短于采样间隔的变化可能不被捕获。
序号和毫秒计时可按 uint32 回绕，应按输出顺序阅读。

## 当前应用事件字段

| 字段 | 含义 |
| --- | --- |
| `dual.config` | 0/1，运行配置是否有效；不等于输出已获许可 |
| `dual.fault` | 位 1 配置、2 遥控、4 IMU、8 电机、16 时序、32 限位、64 数值、128 参考变化、256 视觉、512 跟踪、1024 传输 |
| `dual.enable` | 软件授权掩码，Yaw=1、Pitch=2；不等于实际已 ON |
| `dual.on` | 电机反馈 ON 掩码；是否新鲜需结合 `motors` / `check` |
| `dual.yaw.stage` / `dual.pitch.stage` | 0 UNCONFIGURED、1 STOPPING、2 CHECK_MODE、3 READY、4 PRIMED、5 STARTING、6 RUNNING、7 FAULT |
| `friction.fault` | 位 1 配置、2 命令、4 离线、8 温度、16 周期、32 驱动 |
| `friction.enable_mask` / `friction.online_mask` | 位 1/2/4 分别对应 F1/F2/F3 |
| `friction.phase` | 0 停止、1 升速、2 到位、3 掉速恢复、4 故障、5 单轮/部分轮测试；仅启用到位监测时记录 |
| `imu.stage` | 0 BOOT、1 RESET_WAIT、2 PROBE、3 CONFIG_WRITE、4 VERIFY、5 READY、6 FAULT |
| `imu.fault` | 位 1 SPI、2 芯片 ID、4 配置回读、8 无新数据、16 范围、32 设备状态 |
| `attitude.stage` | 0 校准、1 跟踪、2 丢失、3 配置错误 |
| `attitude.fault` | 位 1 数据、2 时序、4 数据源、8 配置 |
| `attitude.control_valid` | 0/1，含安装确认、新鲜姿态和连续航向等门槛 |

事件编号/名称保留历史兼容项，但旧 `yaw.*`、`dm.on`、`rc.online` 不再由正式双轴应用发布。
遥控细节使用 `rc`，禁止运行原因使用 `check`，故障位说明使用 `faults`；见[USB 排障手册](../../docs/gimbal/usb-troubleshooting.md)。
观察版配置未完成时出现 CONFIG/UNCONFIGURED 是预期结果，不能通过发 USB 命令解除。

## 控制周期

云台 `timing` 和摩擦轮状态报告包含 `dual_timing`、`imu_timing` 或 `friction_timing`。

| 字段 | 含义 |
| --- | --- |
| `calls` | 调用次数，第一次只建立时间基准 |
| `interval_ms` / `max_interval_ms` | 最近/最大调用间隔 |
| `over_limit` | 超过配置上限的次数 |
| `same_ms` | 两次调用落在同一毫秒的次数 |

计划周期为双轴 2 ms、IMU 2 ms、摩擦轮 1 ms；当前异常间隔上限分别为 10/10/5 ms。
周期和上限来自各应用配置，移植或调整后以实际配置为准。计数饱和而不回绕。
这些是毫秒级调用间隔，不是执行耗时、CPU 占用率或栈水位；实板最坏时延仍待测量。
控制保护独立检查周期和数据时效，统计不会续期输入或放行故障。

## 文件与验证

- `module/event_history`：纯 C 状态变化环形记录，调用者持有实例。
- `module/loop_stats`：纯 C 调用间隔统计。
- `application/runtime`：事件名及短临界区同步；只在任务上下文调用。
- `application/gimbal_dual/dual_diagnostics.c` / `application/friction_bench/friction_diagnostics.c`：各应用快照显示。
- `application/diagnostics`：USB 命令和报告调度。

控制/IMU 任务发布时记录，IRQ 不打印。32 条快照约 640 字节，诊断使用静态存储；临界区和任务实时性仍需实板验证。
`module/yaw_angle` 作为可复用算法保留测试，当前双轴执行链使用 `gimbal_servo`，不再使用已移除的单轴应用。

执行 `python3 tests/verify_offline.py` 覆盖记录首次值、去重、覆盖、时间回绕、多实例、应用事件及 USB 查询。
软件测试通过不证明硬件断连一定已送达停机命令；接板后还要验证驱动失联保护、机械限位和明确重新授权流程。
