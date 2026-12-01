# 双轴云台：运行集成与离线验证

Pitch 已指定达妙 DM4310（MIT），Yaw 型号待定。板载 BMI088 的周期状态报告与 `status raw` 均包含 `[imu_telem]`。有效时输出同一次姿态采样的时间戳、参考系编号、板坐标角度和去零偏的三轴陀螺仪读数。首启时可按项留存 USB 回包。[云台实物上板首启清单（传感器与只读 USB）](first-boot.md)

## 用板载 BMI088 检查 LQR＋ESO

在 H723 云台观察固件的 USB 终端输入 `lqr imu`。板子上电后先静置，让 BMI088 的姿态计算完成零偏校准。随后在手动晃动板子时查询，就能看到最近 32 个有效姿态样本的结果。正常间隔为 2 ms，整段约 62 ms。回包中的 `first_ms`、`last_ms` 是实际采样时刻。`lqr` 仍可单独核对固定样本。

每次查询都以这段记录的首帧为零点，按相邻姿态差和实际时间差计算板坐标下的相对 Yaw、Pitch 及其角速度。两轴分别使用原仿真的 LQR＋ESO 单轴核心和各自的仿真参数。USB 显示各轴的 LQR 反馈项峰值 `feedback_peak_mNm` 和 ESO 扰动估计峰值 `disturbance_peak_mNm`，单位为毫牛米，均取绝对值。模型假设电机输入力矩为零。计算只用于读取这段记录，没有向电机发送指令。六轴 Yaw 会漂移，机械轴映射、关节角和负载重力参数仍待实物确认。

`WAITING` 表示还在校准或收集样本，`STALE` 或 `INVALID` 可结合 `imu` 查看传感器状态。`MODEL_REJECTED` 会指出轴、原因和第一个被拒的采样间隔。主机测试通过模拟 BMI088 的 SPI 寄存器分别产生两轴运动，并检查数据过期、传感器故障及时间间隔超限。已完成 ARM 编译，尚未烧录或采集实板日志。[IMU 采样](../../application/gimbal_dual/gimbal_imu.c) · [模型计算](../../application/gimbal_dual/lqr_replay.c)

## 2026-12-01 H723 观察固件的 LQR＋ESO 回放

`gimbal_observe` 加入了 `gimbal-lqr-eso` 的原版 Yaw、Pitch C 控制器。USB 终端输入 `lqr` 会从初始状态回放固件中的 12 组固定角度和角速度，样本间隔为模拟时间 1 ms。每帧分别对照电脑参考值检查两个轴的控制状态、计算力矩和 ESO 补偿力矩，力矩允许的绝对数值误差为 5 µN·m。回放在诊断任务内运行，输入和输出都在内存中。云台实时电机任务仍使用角度 P 和速度 PI。[回放实现](../../application/gimbal_dual/lqr_replay.c)

运行 `make -f Makefile.gimbal -j` 可生成该观察固件。默认从同级目录 `../gimbal-lqr-eso` 编译，参考值取自版本 `3cf6338` 和该版本自带的两轴仿真配置。可以用 Make 变量 `GIMBAL_LQR_ESO_DIR` 指定源码位置，主机测试也接受同名 CMake 缓存变量。缺少该工程时仍可构建基础观察固件，构建会提示缺失，USB 查询返回 `UNAVAILABLE`。

主机 USB 测试得到以下回包。两个 `matched` 分别表示该轴有几帧的全部检查通过，`first_mismatch` 从 1 开始计数，0 表示所有已检查帧均匹配。H723 观察固件已交叉编译，实板回包待验证。

```text
[lqr] source=fixed result=PASS samples=12 yaw_matched=12 pitch_matched=12 first_mismatch=0
```

27 项云台及诊断主机回归全部通过。另在临时测试副本将第 4 帧的 Yaw 参考力矩改动 40 µN·m，结果为 Yaw 匹配 11 帧、Pitch 匹配 12 帧、首个差异在第 4 帧。H723 观察固件的 ELF 包含两个原版控制器入口，关闭 USB 后链接器会移除回放。

## 2026-11-30 选定 LQR + ESO

云台选用 LQR 状态反馈和 ESO 扰动补偿。在本仓库根目录运行 `python3 tools/gimbal/run_lqr_eso_simulation.py`，即可在电脑上从选定的 C 源码编译并运行仿真。入口默认查找同级目录 `../gimbal-lqr-eso`，也可用 `--source` 指定该源码所在目录。[主机仿真入口](../../tools/gimbal/run_lqr_eso_simulation.py)

本次使用版本 `3cf6338`。Yaw 用例比较恒定外力矩下开启和关闭 ESO 补偿时的角度保持误差。Pitch 用例检查重力补偿、保持和限位，多轴用例检查独立控制器之间的状态隔离。三组主机用例全部通过，实物闭环效果待测。

## 2026-10-21 双轴 P/PI 基线

下文的 117 个虚拟硬件工况以及 STM32 云台的实时控制任务均使用角度 P 和角速度 PI。

在本节所述的 2026-10-21 基线中，两轴电机型号均未定型，下文的 DM4310 是该阶段的软件参考。

更新：2026-10-21。正式目录 `/home/hjj/Development/Embedded/fashejigou`，分支 `codex/gimbal-dual-control`。

本轮已完成不依赖实物的双轴运行集成、虚拟硬件、自动回归及控制性能分析。
**用户目前没有云台和两台电机；本轮没有烧录、连接调试器或向真实电机发送指令。**
软件/离线/ARM 验证结果见 [验证记录](validation.md)，实际曲线指标见 [性能报告](offline/performance.md)。
实机通信、标定、运动性能和比赛操作手感仍未验证。

## 三种交付方式

| 版本 | 构建 | 产物/用途 |
|---|---|---|
| 纯软件仿真 | `cmake -S tests -B build/host-tests` 后构建 `virtual_gimbal` | Linux 可执行程序 `build/host-tests/virtual_gimbal`；无串口/网络/调试器访问 |
| STM32 安全观察（云台默认） | `make -f Makefile.gimbal -j8` | `build/gimbal_observe/Meta-Embedded-NG-gimbal_observe.{elf,hex,bin}`；双轴任务运行，CAN 发送编译禁止 |
| STM32 待标定控制 | `make -f Makefile.gimbal-control -j8` | `build/gimbal_controlled/Meta-Embedded-NG-gimbal_controlled.{elf,hex,bin}`；同一任务，硬件参数未配置、输出许可 false |

根 `make` 仍默认摩擦轮应用。ARM GCC 不在 PATH 时通过 `GCC_PATH=/path/to/bin` 指定。

## 真实任务调用链

```mermaid
flowchart TD
    IRQ[UART5 / 视觉 UART / CAN1 IRQ 时间戳队列] --> TASK[FreeRTOS ControlTask 每 2 ms 调用 GimbalTask]
    SPI[SPI2 BMI088 唯一 IMU 任务] --> PIPE[Bmi088Sensor → ImuPipeline → Attitude 快照]
    PIPE --> TASK
    TASK --> RUN[DualRuntimeStep]
    RUN --> RC[dual_remote: DBUS / 拨杆 / 死区 / 曲线]
    RUN --> VIS[gimbal_vision: CRC / 序号 / 单位 / 目标租约]
    RC --> CORE[DualGimbalStep: 模式 / 参考编号 / 安全授权]
    VIS --> CORE
    CORE --> TRAJ[每轴轨迹: 角度 / 速度 / 加减速]
    TRAJ --> SERVO[角度 P → 角速度 PI + 速度/加速度前馈 + Pitch 重力补偿]
    SERVO --> DRIVE[DmMitDrive: 模式回读 / 零力矩预置 / 使能握手 / 健康状态]
    DRIVE --> CODEC[MIT 编码: Kp=Kd=0 / 方向传动 / 力矩限幅]
    CODEC --> PORT[DualPortSendBatch: 双轴同一 CAN1 所有者]
    PORT --> GATE[观察版编译禁止 + 未标定配置禁止 + 运行授权门槛]
```

新固件不是仅编译候选核心。ARM 反汇编检查实际存在
`ControlTask → GimbalTask → DualRuntimeStep → DualGimbalStep`；没有链接不相关的单轴速度控制器。
主机 `dual_task_integration` 也直接运行**正式 GimbalTask 源文件**，从报文输入驱动两台模型电机并验证反馈。

`application/gimbal_control` 只处理协议无关数据。`application/robot_cmd` 管遥控/视觉输入。
`module` 管纯算法/协议/驱动状态机。`application/gimbal_dual` 组合任务，`bsp/dual_gimbal_port` 独占 CAN1/UART5。
虚拟硬件只替换硬件接口；没有另写 PID、模式管理、遥控解析或姿态算法。

## 硬件输出如何默认禁止

1. `hardware_config.c` 的 `output_enabled`、安装/协议/编码器/控制确认均默认 false；两轴 ID 为无效哨兵 `UINT16_MAX`。
2. PMAX/VMAX/TMAX、传动、方向、零位、限位、力矩预算、控制增益未填写；缺任何必需值都不能构成有效配置。
3. 安全观察版 `DualPortSendBatch` 的发送实现被预处理器排除；即使冲突地定义控制版宏，观察版标识仍优先禁止发送。
4. 无输出许可时 CAN1 使用 bus monitoring。编译默认双轴版本不会自动改变电机模式、清错、置零或保存 Flash。
5. 控制版未来完成标定后，还需初始停用、MIT 模式回读、新鲜反馈、IMU 校准/安装确认及回中 OFF，才能通过新一次活动选择使能。

安全观察支持读取原始报文、IMU 和诊断；未配置电机缩放时不会把 CAN 字节冒充有效工程量。
观察版不能发模式查询/失能帧，也不承担让外部已运行电机停机的职责。

## 遥控与视觉

DT7 暂沿用 UART5 DBUS；生产配置通道映射集中在 `hardware_config.c`，方向仍须实物核对。

| 操作 | 双轴运行行为 |
|---|---|
| S1 上/中/下 | Yaw / Pitch / 双轴选择；改变轴选择后需回中 OFF |
| S2 上/中/下 | MANUAL / AUTO / OFF |
| 手动摇杆 | 死区后线性/三次混合曲线 → 关节 rad/s → 轨迹限速/加减速 |
| 松杆 | 轨迹制动后固定角度参考，由角度环保持；与旧速度模式不同 |
| 手动/自瞄切换 | 需要回中，捕获当前空间角、清积分与轨迹速度；入口周期撤销旧力矩 |
| 故障恢复 | 数据恢复不能自动使能；先消除原因、回中 OFF，再主动选择活动档 |

视觉使用现有 34 字节协议，经真实 CRC/解析/序号/目标管理进入双轴运行链。
含 Yaw/Pitch、Yaw speed、目标状态和序号；**没有 Pitch 速度、加速度、曝光时间戳或参考编号**。
只有显式可信的 Yaw speed 用于视觉速度前馈。加速度前馈可使用本地受限轨迹导数，不能称为相机加速度测量。
IMU 参考变化后禁止给旧视觉目标自动换编号；`DualRuntimeVisionSession` 只允许在新鲜回中 OFF 下显式重建会话。

物理视觉 UART 保持未绑定：未来在 `GimbalInit` 前调用 `DualPortBindVisionUart` 绑定已初始化的 UART，
并确认单位/坐标/序号会话。不能使用 UART5 或诊断 USB CDC。该绑定路径已通过假 HAL 测试，实际引脚、波特率待用户硬件确认。

## IMU、限位与前馈

SPI2 的唯一 IMU 任务运行 `Bmi088SensorStep → AttitudeUpdate`，校准、六轴融合、相对连续偏航和故障语义保持独立。
姿态安装确认默认 false。用户已计划按 damiao_pure 副本安装，板卡刚性随 Pitch 平台俯仰；具体芯片轴向、机体系映射和安装误差仍待装板验证，见安装参考研究。
六轴姿态不提供无漂移绝对航向。重初始化产生新的参考编号，旧目标失效。

控制使用空间角/欧拉角速度；Pitch 机械限位使用标定后的编码器关节角，两者不混用。
编码器采用已确认的包络周期展开；超过反馈窗口、发生不可能跳变后锁定位置参考，需停用并重新确认参考，不能盲目拼多圈。

每轴角度 P + 速度 PI，可配置速度前馈、速率滤波、积分限幅、最终转矩限幅和惯量前馈 `J*alpha`。
Pitch 重力项为 `clamp(Kg*sin(theta+offset), ±limit)`；总输出限制后进行条件积分，包含前馈导致的饱和。
未辨识的 J/Kg 不写进硬件配置。大 Roll、强三维耦合和特殊机构需要真实几何/负载证据。

## 故障与观测

任一轴的传感器/驱动/数值/机械越界故障撤销双轴授权；接收时戳不因查询或消费而续期。
停用/故障清空 PI、轨迹和补偿输出。控制任务错过周期不追赶重放旧命令。
CAN 成对提交前仅检查一次队列；第二轴不能取消第一轴的报文。部分提交失败尝试成对停用，后续有界重试。
CAN1 是该应用两轴专用；不能将此实现当作任意多设备共享总线调度器。
发送成功只是 HAL 接受，无法保证已送达电机；总线断开/任务停顿期间仍依赖真实驱动看门狗及硬件保护。

只读 USB `status`/`events` 提供配置门槛、软件授权、反馈 ON、驱动阶段、故障、时间和模块 DISABLED 状态。
`enabled_mask` 与 `motor_on_mask` 分开。查询不会启用电机、清故障、更新租约或改变参数。
日志/参数只在 RAM；没有新增掉电保存或从串口直接写运行实例。

## 交付索引

- [USB 分项排障与独立采集](usb-troubleshooting.md) / [本轮验证记录](usb-validation.md)
- [完整测试、构建与证据](validation.md)
- [117 工况性能报告](offline/performance.md) / [全部定量数据](offline/performance.json)
- [虚拟硬件模型、假设参数与复现](../../tests/virtual_gimbal/README.md)
- [未来实机标定和验收清单](commissioning.md) / [未确认参数记录](hardware-profile.json)
- [用户指定的 IMU 安装参考与坐标研究](imu-mount-reference.md)
- [运行应用接口与所有权](../../application/gimbal_dual/README.md)
- [开源控制方案取舍](open-source-review.md)

原 Git 提交保留。本轮在同一开发分支追加提交，不推送、不改写历史；无关的 `pelican_bike.html` 不纳入本轮。

转矩/积分饱和是明确受约束的运行状态，并非每次限幅都失能；输出和积分始终有界，超出配置跟踪误差/速率等保护门槛才撤权。
虚拟卡住后释放测试同时记录饱和比例与积分峰值，避免用“没有 fault 位”冒充未发生饱和。
