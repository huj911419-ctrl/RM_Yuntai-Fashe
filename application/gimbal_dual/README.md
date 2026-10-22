# 双轴生产运行应用

`gimbal_observe` 与 `gimbal_controlled` 共用本目录；构建选择见 [交付说明](../../docs/gimbal/README.md)。

| 文件/接口 | 调用上下文与职责 |
|---|---|
| `hardware_config.c` | 初始化前复制配置，明确未标定/禁止输出；无假电机参数 |
| `robot.c` / `robot_task.c` | Cube 初始化之后组合唯一控制任务、独立 IMU 任务、只读诊断任务；控制周期 2 ms，喂 IWDG |
| `gimbal.c` | `GimbalTask` 有界排空 CAN64、DBUS128、视觉128，读取一致 IMU 快照，步进运行层并发布快照 |
| `dual_runtime.c` | 单任务拥有输入解析器、两个驱动和双轴核心；原时间戳、成对发送、故障锁存、OFF 恢复策略 |
| `gimbal_imu.c` | 唯一 SPI2 拥有者，复用纯 `imu_pipeline`；安装确认及新参考编号；短锁只复制快照 |
| `dual_diagnostics.c` | `check/rc/imu/can/motors/vision/faults/timing` 只读分项查询；整数毫单位，非有限值安全转换 |
| `bsp/dual_gimbal_port` | CAN1 和 UART5 IRQ 只做有界队列；视觉 UART 需在初始化前显式绑定；观察编译门槛 |

`DualRuntime_s` 的所有 Receive/Step/Session 调用必须属于同一控制任务；中断不能直接调用。
发送回调必须在返回前复制选中的帧，包含部分入队在内的 false 均视为双轴传输失败；紧急批次只允许停用帧。
IRQ 与任务用同一 modulo-2^32 毫秒时钟；队列溢出清弃该批输入并锁存停止，不靠后续运行包盖掉。
配置单位见各公共头文件；角度 rad、速度 rad/s、加速度 rad/s²、转矩为关节 N·m。

软件授权、确认驱动 RUNNING、反馈实际 ON 三者有不同意义。启动两轴时等待新鲜 ON，保持捕获姿态/清积分，避免启动握手期间积累轨迹。
非活动轴持续停用。模块级关闭任一必要输入/轴使组合保持观察状态，不运行半配置双轴系统；遥控拨杆仍支持在完整已标定系统中单独选轴。

本目录的 `gimbal_imu_config.h` / `gimbal_imu.h` 定义当前 IMU 配置与快照；任务使用 `imu_pipeline`，不链接旧 INS/旧视觉 IO。
默认未绑定视觉口的状态是 UNBOUND；不能将编译成功当作物理接收正常。

`BENCH_ENABLE_YAW/PITCH/REMOTE/VISION/IMU/ATTITUDE/USB` 控制组合资源；全关仍启动控制服务喂 IWDG。
双轴的必要遥控授权和故障保护始终生效，没有编译旁路开关。

USB 使用独立 `gimbal_observe` / `gimbal_controlled` 身份，日志标记 `GIMBAL_ONLY`；与摩擦轮分别调试、分别留证，最后再联合。详见 [排障手册](../../docs/gimbal/usb-troubleshooting.md)。CAN IRQ 额外保存最多 8 个不同 ID 的原始帧，诊断只复制缓存，不消耗控制队列、不清控制故障、不发探测帧。

连续数据/故障冻结、USB 分页导出、PC 分析和硬件记录检查见 [记录器工具](../../docs/gimbal/recorder.md)。
