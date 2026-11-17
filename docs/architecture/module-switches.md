# 模块独立开关与逐项验证

统一入口：[application/bench_features.h](../../application/bench_features.h)。1 开启，0 关闭，修改后重新编译。
当前阶段只进行主机测试、仿真和 ARM 编译；下表中的接线、遥控和 USB 观察项目供未来有硬件时逐项确认。

## 正式构建与输出边界

| 固件 | 构建命令 | 输出条件 |
| --- | --- | --- |
| 双轴安全观察 `gimbal_observe` | `make -f Makefile.gimbal` | CAN 发送编译禁止，只被动接收；不能发送查询、握手或停机帧 |
| 双轴待标定控制 `gimbal_controlled` | `make -f Makefile.gimbal-control` | 硬件配置、安装确认及输出许可默认未完成；配置完整后仍需新鲜输入与显式授权 |
| 三摩擦轮 `friction_bench` | `make` 或 `make -f Makefile.friction` | 由独立摩擦轮配置、输入来源、解锁和故障状态决定 |

云台与摩擦轮分开编译、调试、采集日志，最后再联合。模块开关只选择资源，不是运行命令。
双轴已有实际 `GimbalTask → DualRuntimeStep → DualGimbalStep` 调用链，包括轨迹、角度/角速度环、视觉和重力补偿；详见[双轴说明](../gimbal/README.md)。

## 开关表

| 开关 | 适用应用 | 关闭后的行为 |
| --- | --- | --- |
| `BENCH_ENABLE_USB` | 两种应用 | 不初始化 USB CDC、不绑定诊断、不创建诊断任务 |
| `BENCH_ENABLE_BOARD_DIAGNOSTICS` | 两种应用 | USB 不读取板级外设/电源/系统诊断；应用报告仍可用 |
| `BENCH_ENABLE_RTT_LOG` | 两种应用 | 关闭受该开关控制的应用 RTT 日志；通用底层日志仍由其自身配置管理 |
| `BENCH_ENABLE_EVENT_HISTORY` | 两种应用 | 不追加 RAM 事件；`events` 显示 DISABLED |
| `BENCH_ENABLE_REMOTE` | 云台 | 不启动 UART5 DBUS 接收，禁止双轴输出 |
| `BENCH_ENABLE_YAW` / `BENCH_ENABLE_PITCH` | 云台 | 关闭任一必要轴都禁止双轴输出；**两者同时为 0 才不启动 CAN1 服务** |
| `BENCH_ENABLE_VISION` | 云台 | 不启用视觉 UART 接收；物理 UART 即使开关开启也需显式绑定；自瞄需要有效目标 |
| `BENCH_ENABLE_IMU` | 云台 | 不创建 SPI2 BMI088 任务，姿态也停用，禁止双轴输出 |
| `BENCH_ENABLE_ATTITUDE` | 云台 | 保留 IMU 原始采集，关闭校准/解算，禁止双轴输出 |
| `BENCH_ENABLE_FRICTION` | 摩擦轮 | 不注册 DJI 电机，不执行整组控制；调参不可用 |
| `BENCH_ENABLE_F1/F2/F3` | 摩擦轮 | 分别关闭对应轮的注册与控制；关闭轮无需填写有效 ID |
| `BENCH_ENABLE_FRICTION_REMOTE` | 摩擦轮 | 不启动摩擦轮 UART5 RX；默认改选 USB（若开启）；与云台遥控开关独立 |
| `BENCH_ENABLE_SPEED_READY` | 摩擦轮 | 关闭整组到位观察；逐轮控制和保护仍生效 |
| `BENCH_ENABLE_VOFA` | 摩擦轮 | 不绑定 VOFA 传输、不输出波形；当前 UART10 适配仅用于遥测 |
| `BENCH_ENABLE_RTT_COMMAND` | 摩擦轮 | 不读取 RTT 控制命令，可与日志独立选择 |
| `BENCH_ENABLE_PARAMETERS` | 摩擦轮 | 停用完整参数包导入/导出；不自动保存 Flash |

`BENCH_ATTITUDE_ACTIVE`、`BENCH_FRICTION_MASK` 等是派生值，不要手改。
USB 的模块报告区分 DISABLED、未绑定、未配置、没有数据和过期数据；开关开启不能证明设备正常。
`BENCH_ENABLE_COMMAND_AUTHORITY` 是已移除单轴应用的无效开关，现已删除；双轴遥控授权始终生效。
摩擦轮两个正式构建入口默认设置 VOFA=1、RTT_COMMAND=0；头文件默认值用于未覆盖的组合，实际以构建参数和模块报告为准。

## 云台逐项观察

以下均使用 `Makefile.gimbal`，保持 USB=1。表头为 `BENCH_ENABLE_` 后缀。
这是未来接板的被动观察顺序，所有组合都禁止 CAN TX。

| 项目 | REMOTE | YAW | PITCH | VISION | IMU | ATTITUDE | 主要查询 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| 电脑通信 | 0 | 0 | 0 | 0 | 0 | 0 | `version`、`ping`、`status` |
| 遥控 | 1 | 0 | 0 | 0 | 0 | 0 | `rc`：原始字节、有效帧、通道与拨杆 |
| IMU 原始值 | 0 | 0 | 0 | 0 | 1 | 0 | `imu`：寄存器检查、原始采样与温度 |
| 姿态解算 | 0 | 0 | 0 | 0 | 1 | 1 | `imu`：静止校准、轴向、连续相对 Yaw；安装确认仍独立 |
| CAN 被动观察 | 0 | 1 | 1 | 0 | 0 | 0 | `can`：状态及原始帧；未标定时不推断电机身份/工程量 |
| 视觉接收 | 0 | 0 | 0 | 1 | 0 | 0 | `vision`：绑定状态、CRC/序号/目标新鲜度 |
| 完整双轴观察 | 1 | 1 | 1 | 1 | 1 | 1 | `check`、`motors`、`faults`、`timing` 与各输入 |

没有主动发送端时，CAN 观察可能没有帧；观察固件不会主动查询电机或替其他设备确认接收。
关闭 IMU/姿态不能运行旧的遥控速度模式；完整已标定配置中的遥控单轴选择，与编译关闭某轴是两种操作。
视觉 UART 保持未绑定，必须在初始化前通过 `DualPortBindVisionUart()` 绑定已确认接口，不能占用 UART5 或诊断 CDC。
USB 云台诊断查询保持只读，不使能、清故障或修改标定。另有独立 `param` 事务，只在停用态修改六个 RAM 控制增益，受 `BENCH_ENABLE_PARAMETERS` 控制，详见 [WaveLab 参数工作台](../wavelab.md)。[USB 排障与采集](../gimbal/usb-troubleshooting.md)列出了诊断流程。

例如构建仅 IMU 原始采集版本：

```bash
make -f Makefile.gimbal BUILD_DIR=build/imu-raw "BENCH_DEFINES=-DBENCH_ENABLE_YAW=0 -DBENCH_ENABLE_PITCH=0 -DBENCH_ENABLE_REMOTE=0 -DBENCH_ENABLE_VISION=0 -DBENCH_ENABLE_ATTITUDE=0"
```

## 摩擦轮逐项验证

使用 `make -f Makefile.friction`。只选 F2 时设置 FRICTION=1、F1=0、F2=1、F3=0。
在 [friction_config.h](../../application/friction_bench/friction_config.h) 核对该轮实际 CAN/ID/方向；编号始终为 F2。
掩码 F1/F2/F3 对应 1/2/4，全部为 7。请求包含关闭轮时整条命令拒绝。

摩擦轮 USB 的 `off/set/pid/ramp` 和停机来源切换独立于云台，见[摩擦轮 USB](../../application/friction_bench/USB_LOG.md)与[遥控说明](../../application/friction_bench/REMOTE.md)。
查询/日志不续期，恢复输入不自动解锁。速度到位不能当作供弹许可。
旧 CAN 适配器在首个电机注册时启动三个 CAN 控制器；关闭轮不注册、不计算 PID，但共用电流帧可能保留其零槽位。

## 保护、资源与复现

- 纯算法核心不读取开关；应用层选择任务和资源。`DualPortInit()` 是一次性初始化，不用于运行时热切换。
- 超时、限位、温度、数值检查和故障锁定没有绕过开关。必要资源关闭时双轴保持禁止输出。
- Cube 外设基础初始化仍执行；关闭应用资源不等于切断电源。
- 全关仍保留应用控制服务喂 IWDG；没有另加后台喂狗任务来掩盖控制任务卡死。
- 更换 `BENCH_DEFINES`、优化选项或工具路径会触发 Make 重建；并行配置必须使用不同 `BUILD_DIR`，不能并发写同一目录。

```bash
python3 tests/verify_offline.py --jobs 8
python3 tools/gimbal/verify_firmware.py --gcc-path /path/to/arm-toolchain/bin --jobs 8
```

前者运行主机回归和隔离组合；后者构建三种正式固件及模块隔离变体，检查 ARM 调用链和观察版无发送符号。
两者都不烧录。每次生成的报告以实际输出目录为准；已保存的历史结果见[离线验证](../gimbal/validation.md)，不能替代实板验收。
