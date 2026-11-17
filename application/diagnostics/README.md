# USB 硬件诊断

面向独立 `gimbal_observe` / `gimbal_controlled` 云台固件和 `friction_bench` 摩擦轮固件，共用诊断框架，各自报告自己的设备。云台和摩擦轮先分别调试、分别留日志，最后再联合。
云台默认每 1000 ms 输出简短状态，摩擦轮保留自己的报告和日志模式。诊断查询不使能电机、不刷新控制命令租约、不修改 PID、不自动清除故障。
摩擦轮固件另有 USB `off/set/pid/ramp` 控制命令，原有语法保持；云台固件不注册这些命令。
云台分项命令和 Linux 一键采集见 [云台 USB 排障手册](../../docs/gimbal/usb-troubleshooting.md)。
[摩擦轮 USB 日志](../friction_bench/USB_LOG.md)：`log 1` 输出故障原因，`log 2` 输出可复制给 AI 的运行数据和每秒摘要；UART VOFA 保持原样。

模块选择见 [`bench_features.h`](../bench_features.h) 和 [逐项验证说明](../../docs/architecture/module-switches.md)。USB、板级诊断和事件记录可分别关闭；状态报告中的 `DISABLED` 表示本次构建主动关闭，不是设备离线。USB=0 时不枚举 CDC，也没有 USB 报告。

## 连接电脑

1. 当前阶段只编译：云台观察 `make -f Makefile.gimbal`、待标定控制 `make -f Makefile.gimbal-control`、摩擦轮 `make -f Makefile.friction`。以下连接步骤供未来有硬件并装载对应固件后使用，本轮不烧录。
2. 用支持数据传输的 USB 线连接 DM-MC02 板卡原生 USB 与电脑。无需选择调试 UART。
3. 在设备管理器找到新增的 COM 口，使用任意文本串口终端打开，选择 115200、8N1、UTF-8，发送结尾加换行。固件默认持续报告；没有开机横幅也可发 `version` 或 `status`。
4. 先发 `ping`，收到 `[pong]` 说明电脑发送、板端解析和回复这条链路工作。再看 `status` 里的各设备反馈。

USB 使用 STM32 CDC 虚拟串口，115200 是终端设置值，不决定 USB 总线速率，也不会配置 UART5。
手册打印页 5、8、15（PDF 页 7、10、17）确认 USB 全速、BMI088 和 PA11/PA12 引脚；工程使用 OTG_HS 外设的内置全速 PHY，故 `HS` 文件名不代表 480 Mbps 高速。
现有 USB VID:PID 为 `0483:5740`，产品名 `STM32 Virtual ComPort`；这组 VID:PID 并非本板独有，应按插拔新增端口/设备序列号确认。

USB 供电不能证明外部电机已有 24 V。电源行显示的是 GPIO 输出指令，当前没有采样实测电压。
如果主程序在 USB 初始化之前卡住或进入 Error_Handler，USB 无法打印原因，需要使用调试器或已有 RTT；本实现不是上电前故障记录器。

## 电脑端可选脚本

脚本是普通 Python 工具，不依赖本人的绝对路径；可移植到其他电脑。

```powershell
python -m pip install pyserial
python tools/usb_console.py --list
python tools/usb_console.py --profile gimbal --port COM7 --log logs/gimbal/board.txt
```

把 COM7 换成实际端口。在脚本窗口输入下表命令，`exit` 或 Ctrl+C 退出。脚本显示接收时间并追加保存 UTF-8 文本，断开后每秒重连同一端口。
如果 Windows 重分配了 COM 号，重新 `--list` 再启动；脚本不擅自挑选别的串口，不重放断线期间输入的命令。
`--profile gimbal/friction` 过滤交互工具的应用命令；不自动识别板端固件。需要核对身份并保存完整报告时使用 `tools/usb_capture.py --profile gimbal --port COM7`，它先检查 `version`，类型不符就终止。采集目录按应用分开。
日志中的电脑时间是接收时间，固件 `uptime_ms` 是板端开机毫秒；两者都不是每个传感器的同步采样时间。

## 命令

| 命令 | 作用 |
| --- | --- |
| `help` / `version` | 固件应用名、构建时间、协议版本、单位、命令表 |
| `ping` | 回复板端开机时间，检查往返通信 |
| `status` | 查询应用简报；云台列出配置、输出门槛、两轴/遥控/IMU/视觉新鲜度；前一份未发完时回复 BUSY，请稍后重试 |
| `status detail` | 仅摩擦轮：手动查询详细中文状态及参数 |
| `status raw` | 查询板级、USB、CAN 原始字段及应用摘要；云台详情使用下述分项命令 |
| `check / rc / imu / can / motors / vision / faults / timing` | 仅云台：阻止原因、遥控、姿态、CAN、双轴、视觉、故障、时序，只读 |
| `events` | 查询 RAM 最近 32 条状态首次观测/变化；记录满后覆盖最旧条目，复位丢失历史 |
| `stream on` / `stream off` | 开启/关闭周期报告，仍可手动查询 |
| `period 5000` | 状态报告周期改为5秒，允许200～10000 ms；摩擦轮默认5000 ms，云台默认1000 ms |
| `log 1` / `log 2` | 仅摩擦轮：故障报告 / AI 运行日志，不改变电机运行状态 |
| `log period 20` | 仅摩擦轮：运行日志周期 20～1000 ms，默认 20 ms |
| `param info/read/begin/field/commit/state/abort` | 独立 RAM 参数事务，停用态整组提交并读回；摩擦轮 13 项、云台六增益。使用 [WaveLab 工作台](../../docs/wavelab.md)，不改变使能或标定许可 |

周期设置仅存在 RAM，不写 Flash；重新开串口保留设置，板卡复位恢复默认。重新枚举或 DTR 改变会开始一个新诊断会话并重新输出横幅。
DTR 不作为发送必需条件，兼容不置 DTR 的串口助手。部分终端只关窗口、不通知设备；此时用 `version` 查询。
CR、LF、CRLF 均可结束命令。最长 79 个可打印 ASCII 字符；非法字节、过长输入、接收丢失或半条命令停顿超过 2 秒，丢弃至下一换行。
本接口使用文本，不能和 VOFA JustFloat 二进制帧混在同一个 CDC 字节流。原有 VOFA 使用独立 UART10 发送适配，当前不接收调参命令。

## 如何判断硬件通不通

| 日志部分 | 证据与含义 |
| --- | --- |
| `board` | CPU 时钟、芯片 UID、RCC 原始复位标志；`reset_sticky` 是自上次清除以来的累计标志 |
| `rtos` | FreeRTOS 剩余/历史最小堆、USB 任务最大轮询间隔；当前没有启用任务栈水位 API |
| `power` | 三路电源控制脚 ODR 高低；`voltage=NOT_MEASURED`，不能据此确认负载供电 |
| `usb` | 枚举状态、DTR/RTS、会话、RX 字节/丢弃、TX 入队/完成、忙和错误计数 |
| `CAN1/2/3` | 外设是否启动、标称位速率、HAL 错误、Bus-off、TEC/REC、LEC、TX 空位/挂起 |
| `DBUS` | UART5 原始字节、有效帧计数、最近帧年龄、通道、开关和键值 |
| `motor YAW/PITCH` | 各轴握手阶段、已配置 ESC_ID/MASTER_ID、有效反馈计数、年龄、故障、目标/转矩/积分/限位；未配置时不解释原始帧 |
| `dual / authority / health` | 控制任务新鲜度、配置和输出门槛、上次软件授权、反馈 ON、各输入状态；STALE 时不能当作当前运行证明 |
| `can_rx` | 被动缓存最多 8 种标准 DLC8 CAN ID 的最新原始帧；不推断电机身份、不写入 ID |
| `BMI088` | SPI 初始化状态、寄存器配置/检查阶段、采样计数、年龄、温度、三轴加速度/角速度 |
| `attitude / angles` | 静止校准进度、姿态/航向有效性、安装轴确认、RPY、连续相对 Yaw和参考编号 |
| `F1/F2/F3` | 配置 CAN/ID/方向、反馈在线/过期、RPM、原始电流、温度、PID 分项/参数/输出 |
| `readiness` | 转速达标阶段、逐轮达标掩码；不代表允许供弹，也不能使用过期快照 |
| `console` | 周期、跳过报告、丢弃整行、拒绝输入、排队字节；结尾 `complete=1` 表示本次报告成功入队 |
| `dual_timing` / `imu_timing` / `friction_timing` | 调用次数、最近/最大调用间隔、超期/同毫秒次数；不是执行耗时或 CPU 占用率 |

事件字段与周期统计的详细含义见 [运行记录说明](../runtime/README.md)。事件只记录到状态变化，不代表每个硬件异常都能被保存；同一故障持续存在不会重复刷满记录。

状态含义严格区分：

- `UNCONFIGURED`：尚未填 ID 等必需配置。以当前配置报告为准，不能据此诊断接线故障。
- `NOT_STARTED` / `NOT_MONITORED` / `NOT_ENABLED`：此固件没有启动、观察或启用该功能，不冒充离线故障。
- `STARTED_NO_LINK_PROOF`：CAN 控制器已经启动，但这不足以证明电机响应；看具体设备有效反馈。
- `NO_BYTES`：遥控 UART 没收到字节；`NO_FRESH_VALID_FRAME`：没有新鲜有效 DBUS 帧，可能协议/格式错误或已断线。
- `NO_FEEDBACK`：从未收到该电机的有效反馈；`STALE`：旧数据已超过对应时限。没有历史样本时，age 数字是开机时间差，需结合 valid/count 看。
- `ONLINE`：最近收到了有效设备数据；电机仍可能处于关闭或故障状态，另看 state/fault/enable。
- `BUS_OFF` / `ERROR_PASSIVE` / `FAULT`：分别是 CAN 总线状态和驱动/算法故障；报告给出原始码和相关提示。

特别注意：`tx_queued` 只代表本地入队，USB `tx_complete` 只代表 USB 传输完成，均不证明目标应用处理了数据。
报告各行来自不同任务的独立一致性快照，不是所有设备同一时刻的原子照片；每个反馈都有年龄。
读取 CAN PSR/ECR 会按芯片规则清除 LEC/CEL 的历史状态，其他底层代码也可能读取，所以 LEC=7 不代表历史上从无错误。
当前位速率按该板未启用额外 CAN 时钟校准分频的配置计算，移植时应核对实际时钟链。

## 双轴云台为什么没有运行

先执行 `check`。默认 `UNCOMMISSIONED`、`OUTPUT_BUILD`（观察版）、`OUTPUT_PERMISSION`、`IMU_MOUNT` 是预期的未标定门槛，不能靠调整 PID 或发 USB 命令解除。
`faults` 展开控制故障位，`motors` 区分未配置、没有数据、过期和驱动阶段；`events` 留下最近 32 条状态变化。
原因为零不等于电机已 ON，旧 ON 位也不证明当前在线。原因消失后仍需明确回中 OFF，再选择活动档，数据恢复不会自动使能。
完整命令、字段单位、实际排查顺序和采集方式见 [云台 USB 排障手册](../../docs/gimbal/usb-troubleshooting.md)。

## 故障定位顺序

1. **没有 COM 口**：确认板上固件包含 USB 功能、USB 数据线、板卡接口、电脑设备管理器、程序是否走到 `MX_USB_DEVICE_Init`。不应先改 PID。
2. **有 COM 但无报告**：确认端口无其他程序占用；发换行，再发 `version` / `stream on` / `ping`。查看是否刷错固件或早期任务创建失败。
3. **CAN 报错/电机无反馈**：核对独立电机电源、共地、CAN-H/L、终端电阻、位速率、ID；CAN 初始化成功不等于接线成功。
4. **DBUS 无有效帧**：原始字节为 0 时先查接收机电源、配对、PD2；有字节时再查 DBUS、100k/8E1、反相，不把 SBUS 当 DBUS。
5. **BMI088 报错**：看 SPI、芯片 ID、配置读回、数据更新、范围、设备状态分别是哪一位；不要带故障强行使用旧角度。
6. **IMU 一直 CALIBRATING**：电机保持关闭、板子静止；晃动会重置校准窗口。用户已计划随 Pitch 平台安装，具体轴向和安装误差仍待实物确认，所以默认 `control=0`；见[安装参考研究](../../docs/gimbal/imu-mount-reference.md)。
7. **运行一段时间后任务/反馈 STALE**：检查任务间隔、命令租约、IO 历史错误和队列溢出，再考虑控制参数。

姿态仍是六轴相对航向，会漂移；连续 Yaw 跨过欧拉奇异区后不能再作为可靠连续角。
当前双轴运行链含轨迹规划、角度/角速度环、重力补偿和视觉适配；输出默认禁止，具体状态见独立云台报告。

## 分层和移植

```text
应用快照 ──> dual_diagnostics / friction_diagnostics
                  │
            diagnostics（查询、报告周期、应用命令钩子）
                  │
            text_console（纯 C，实例、队列、组行）
                  │
            usb_console_port（STM32 CDC、IRQ 缓冲）
                  │
            Cube USB Device → 电脑

board_status 单独提供 H723 外设/RTOS 状态；diagnostics_task 单独绑定 FreeRTOS。
```

- 只迁移文本控制台：复制 `module/text_console`，实现 session/read/write 三个回调。`write` 必须在返回成功前复制数据，异步硬件不能借用调用方缓冲。
- 使用别的 MCU/RTOS：替换 `usb_console_port`、`board_status`、任务入口；纯 C 控制台与业务快照报告可保留。
- STM32 当前适配器在 USB 初始化前替换 `USBD_Interface_fops_HS` 回调表；没有修改 Cube 生成文件。移植到不同 ST USB 库需核对接口、类指针、回调生命周期。
- 该 CDC 必须独占，不能同时调用旧 `USBInit`、`CDCInitRxbufferNcallback`、`CDC_Transmit_HS` 或另一套 USB 日志/VOFA。
- 此工程 USB DMA 关闭。移植到 DMA/Cache 路径必须处理缓存一致性和缓冲地址，不能原样宣称可用。
- BSP 的初始化先于 `MX_USB_DEVICE_Init`，后者仍由现有默认任务启动；诊断不抢先初始化 USB，也不手动重复初始化。
- 板端无动态日志分配。控制台 8 KiB TX 环、1 KiB RX 环，TX 持有 128 B 私有缓冲直到传输完成。USB 任务栈 1024 个 32 位字（4 KiB），低于控制和 IMU 任务优先级。
- 每次轮询最多处理 64 B RX、2 条命令和 128 B TX；IRQ 不格式化输出。前一份报告未排空时跳过新周期报告并计数，不累积无限日志。
- 新会话先输出横幅/初始报告，再处理电脑命令；已经提交给 USB 的一包无法靠软件队列撤回，重开串口时按新的报告头识别会话。
- CDC 生命周期检查和发送提交用一次短临界区防止拔线释放类对象；不等待发送完成。必须上板测量最坏临界区、任务耗时和栈余量，离线测试不证明实时裕量。
- 周期报告采用可读的整数单位：`mrad_s/1000` 为 rad/s，`mm_s2/1000` 为 m/s²，`cC/100` 为摄氏度，`ppm/1e6` 为四元数，`urad_s/1e6` 为 rad/s。无效标志下的历史数值仅供排查。

## 验证边界

`tests/diagnostics/` 直接编译实际控制台、CDC 适配器和两套报告，覆盖未枚举、NULL 类对象、异步 TX 缓冲、发送忙、RX 溢出、分包/非法输入、时间回绕、重连、命令白名单、长报告和过期反馈。
HAL/USB/设备快照在主机测试中由桩提供，并非真实 USB 枚举、电机或传感器验证。
使用 `tests/verify_offline.py` 可一次运行全部测试，成功后删除它创建的临时构建目录；测试源不进入固件构建清单，保留它们不会增加板端体积。
上板后仍需实际检查 COM 枚举/拔插、`ping` 往返、持续收发、逐个硬件反馈、CPU/内存和任务实时性；本轮没有连接实物测试。
