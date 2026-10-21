# 云台原生 USB 排障

云台、摩擦轮先独立开发和调试，分别保存日志，最后再联合。当前用户没有实物；本文连接步骤供未来使用，本轮只做软件测试和编译，没有连接串口、烧录或驱动电机。

## 先看这三个命令

连接控制板原生 USB CDC 后，发送一行命令并等待输出完成：

```text
version
stream off
check
```

`version` 应显示 `profile=gimbal_observe` 或 `profile=gimbal_controlled`。若显示 `friction_bench`，这是摩擦轮固件，使用其[独立排障说明](../../application/friction_bench/USB_LOG.md)。
`stream off` 只关闭周期打印，便于阅读手动查询，不改变电机控制。`check` 按中文提示给出当前阻止运行的原因。

当前未标定固件的预期结果包括：`UNCOMMISSIONED`、`gate=0`、`port_tx=0`、电机 `UNCONFIGURED`、`esc/master=0xffff`、视觉 `UNBOUND`、IMU 安装未确认。没有数据时不能把打印的零当成正常反馈。`0xffff` 是未分配标记，**不是待写入电机的 ID**。

观察版编译禁止 CAN TX，并使用总线监听模式，不发送请求或 ACK；不能保证观察到需要命令触发的电机反馈，也不能令外部已运行电机停机。待标定控制版同样默认禁止输出。USB 查询不能解除门槛。

## 分项命令

| 命令 | 看什么 | 最适合排查 |
|---|---|---|
| `check` | 配置、输出许可、安装确认、IMU/遥控授权和重新授权要求 | “为什么不运行” |
| `rc` | UART5 收到/消费字节数、有效帧序号、帧年龄、4 通道、S1/S2、通道映射、解析后的模式/速度 | “没有遥控数据”“拨杆/方向不对” |
| `imu` | SPI 就绪、BMI088 启动阶段/故障位、样本数、静止校准进度、姿态参考、角度/陀螺/加速度/温度 | “姿态不更新”“一直校准”“方向不符” |
| `can` | CAN1 Bus-off、TEC/REC、接收/发送/丢弃统计、被动保存的原始 CAN ID 和 8 字节数据 | “有没有报文”“未知反馈 ID”“总线报错” |
| `motors` | Yaw/Pitch 分别的配置、握手阶段、反馈时效、故障、温度、机械角、参考角、转矩、积分、限幅 | “只有一轴异常”“握手停在哪一步”“限位/饱和” |
| `vision` | UART 是否绑定、坐标会话是否配置、字节数、有效更新数、丢失锁存、目标/姿态参考 | “有字节没目标”“坐标会话不匹配”“目标掉线” |
| `faults` | 双轴控制故障的中文原因、两驱动原始故障位、传输故障历史、恢复要求 | “突然失能”“恢复数据后仍不动” |
| `timing` | 控制/IMU 调用间隔、最大间隔、超期次数、快照年龄 | “反馈变旧”“周期偶发超时” |
| `events` | RAM 最近 32 条状态首次观测或变化 | 回看故障前后；复位丢失，满后覆盖 |
| `status` / `status raw` | 应用摘要 / 板级、USB、CAN 原始字段与应用摘要 | 看整体状态和 USB 丢弃/忙计数 |
| `ping` / `help` | 往返确认 / 命令表 | 检查电脑至板端解析和回复链路 |

查询格式示意（不是实机日志）：

```text
=== gimbal motors t_ms=5000 ===
[motor YAW] UNCONFIGURED ...
[motor_config 0] esc=0xffff master=0xffff ...
[motor PITCH] UNCONFIGURED ...
=== end gimbal motors complete=1 ===
```

`complete=1` 表示本份文本成功入队。电脑采集还须收到结尾；它不证明传感器或电机正常。`[BUSY]` 表示前份输出未排空，等待后重发，不能当设备故障。`complete=0`、无结尾或断线都应保留为不完整证据。

## Linux 一键留证

以下命令只在未来接入对应板卡时运行。先确认实际端口，只允许一个终端占用串口。

```bash
cd /home/hjj/Development/Embedded/fashejigou
python3 -m venv .venv-usb
. .venv-usb/bin/activate
python -m pip install pyserial
python tools/usb_console.py --list

# 将下面路径替换为实际 /dev/serial/by-id/...，不要照抄占位路径。
python tools/usb_capture.py --profile gimbal \
  --port /dev/serial/by-id/实际设备 \
  --output logs/gimbal/first-check
```

工具先用非法输入字节加换行作废上个终端残留的半条命令，再停止周期打印、请求 `version` 并核对固件身份，最后依次查询板级状态、8 项云台状态和事件。不发送运行、参数、使能、清故障或标定命令，不自动选择端口，不重连/重放。作废输入会使 `rejected_commands` 增加 1，这是工具建立输入边界的预期行为。

输出目录必须是新的，包含 `capture.txt`（带电脑时间的完整接收文本）与 `capture.json`（固件身份、查询内容、完整/失败状态）。失败时退出码非零并保留已有文本；不要把 `complete=false` 改成通过。采集结束保留 `stream off`，需要周期显示时手动发 `stream on`。

摩擦轮单独采集，使用另一个目录和显式类型：

```bash
python tools/usb_capture.py --profile friction \
  --port /dev/serial/by-id/实际设备 \
  --output logs/friction/first-check
```

摩擦轮采集只发 `status raw` 和 `events`，不发云台分项命令。原有摩擦轮控制和 `log 1/2` 流程保持独立。

需要手动查询时：

```bash
python tools/usb_console.py --profile gimbal \
  --port /dev/serial/by-id/实际设备 --log logs/gimbal/manual.txt
```

交互工具的 `--profile` 是命令过滤器，身份请自行看 `version`；自动采集工具才强制核对固件身份。交互工具断线后只重连原端口，丢弃断线期间的命令。115200 是 CDC 终端设置值，不决定 USB 速率，也不配置遥控 UART5。Windows 将端口替换为实际 `COMx` 即可。

## 按现象定位

1. **没有 USB 串口**：检查数据线、原生 USB 接口和电脑识别；确认固件没有关闭 USB。若程序在 USB 初始化之前停止，需要 ST-Link/RTT 定位，USB 无法报告尚未启动的自身。
2. **有串口但不回复**：关闭其它占用程序，发送换行，再发 `ping`、`version`。先确认应用身份和连接状态。
3. **遥控没反应**：`rc` 的 `rx_B=0` 查接收机/配对/接线；字节增加而有效序号不增，查 DBUS 格式、UART5 配置和反相；序号增加后检查通道、S1/S2 和回中状态。USB 不代替 DBUS。
4. **不知道 CAN 是否收到东西**：`can` 看缓存。只要出现原始帧即可核对抓到的 ID；不能据此自动认定哪个是 Yaw/Pitch 或填写 ID。缓存为空还可能因为监听模式不发请求/ACK，不能直接判断接线坏。
5. **一轴无有效反馈**：比较 `motors` 两轴的 `configured/seen/frames/age`，再对照 `can`。未确认协议缩放前只看原始字节，不把错误缩放后的角度用于调参。
6. **IMU 卡住**：`imu` 区分 `PROBE`（芯片 ID）、`CONFIG_VERIFY`（寄存器读回）、`FAULT` 与校准；六轴 Yaw 会漂移。安装必须确认是否随 Pitch 俯仰及坐标轴，不只是“随云台转”。
7. **视觉不更新**：`UNBOUND` 先完成独立 UART 的确认与绑定；有字节无更新查 34 字节协议、CRC、序号、单位与参考会话。视觉 UART 不占用诊断 CDC 或 UART5。
8. **中途失能**：先保存 `faults/events/timing` 再排原因。数据恢复不自动使能；需消除原因、回中 OFF，再明确选择活动档。USB 无清故障或绕过保护入口。

## 如何读数

- `NO_DATA`：没有历史有效数据；`UNCONFIGURED`：配置不足；`UNBOUND`：未绑定输入；`DISABLED`：本次构建关闭。它们不是同一个“离线故障”。
- `FRESH`：最近数据且通过当前显示条件；不等于电机处于运行状态。`STALE`：超时；`INVALID`：有近期数据但无效或故障。驱动阶段/故障与新鲜度要同时看。
- `last_enable_mask` 是上次控制授权，`reported_on_mask` 是上次控制采样看到的反馈 ON。若 `task=STALE`，不能把两者当作当前状态。`motor_data` 在无数据或过期时仅供回溯。
- `ch_milli/1000` 是归一化摇杆；`mrad/1000` 是 rad；`mrad_s/1000` 是 rad/s；`mm_s2/1000` 是 m/s²；`mNm/1000` 是 N·m；`cC/100` 是 ℃。电机 `temp_C` 本身是 ℃。非有限数或溢出安全转整数，无效标志下不得使用数值控制。
- 电机 `pos_mrad` 是编码器机械关节角，`target_mrad` 是空间角参考，两者不可直接相减当跟踪误差。位置/转矩及限位仅在配置确认后才有物理意义。
- CAN 缓存最多 8 种标准数据帧 ID，只接收 DLC=8。相同 ID 更新最近一帧与计数，满后新 ID 循环替换，计数随替换重置；不是完整总线录波。`queued_rx` 统计控制队列成功入队，缓存也能记录队列满时看到的帧，两者不必相等。
- `age_ms` 以板端接收/采样时刻计算，电脑日志时间是收到文本的时刻；视觉接收年龄不包含相机曝光至接收的全部延迟。控制、IMU、端口快照分别一致，不是跨任务同时采样。
- `timing` 表示任务调用间隔，不是执行耗时或 CPU 占用率。CAN 发送计数仅证明 HAL 接受；GPIO 电源状态不是实测电压。
- 读取 CAN 状态寄存器会按芯片规则清除部分 LEC/CEL 历史；查询不清软件控制故障或故障历史。`history` 是本次上电 RAM 累计，不等于当前故障。

## 开发与验证边界

云台查询从已发布状态读取，不修改控制对象，不更新遥控租约，不推进握手。CAN IRQ 仅有界更新被动缓存，不格式化文本；诊断不出队控制报文。输出报告有固定大小、逐行截断/丢弃统计和背压，周期打印不无限积压。

软件测试记录见 [USB 验证记录](usb-validation.md)。仍需有实物后检查 CDC 枚举/拔插、持续传输、任务栈余量、临界区耗时、各传感器与真实 CAN 行为。离线通过不代表实机验收或比赛性能通过。
