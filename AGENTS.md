# Repository Guidelines

## 当前项目目标与约束

本仓库正式应用只保留：**双轴云台**（安全观察和待标定控制）以及**三摩擦轮控制**。开发、评审和讲解先关注控制逻辑：输入、状态转换、反馈和故障退出；电机选型单独记录，不从型号推断控制参数或验证结论。不再建立与维护废弃的旧机器人应用、专属命令或构建目标。通用硬件驱动和可复用算法可以保留，不允许再次把废弃应用默认编进新固件。

- 主控目标为 DM-MC02 / STM32H723VGT6、BMI088。用户已指定 Pitch 为达妙 DM4310（MIT），并给出协议满量程 12.5 rad、30 rad/s 和 10 N·m。Yaw 型号待定。两轴计划共用 CAN1，UART5 用于 DBUS。电机精确后缀、固件、CAN ID、传动比、限位、允许输出的力矩和 IMU 安装方向均待实物确认。
- 本阶段只进行主机测试、虚拟电机仿真和 ARM 编译；不烧录、不使能实机、不猜测硬件配置。配置未完成时默认拒绝输出。
- `make -f Makefile.gimbal` 构建 `gimbal_observe`：CAN TX 编译禁止。`make -f Makefile.gimbal-control` 构建 `gimbal_controlled`：未标定配置同样禁止输出。`make` / `make -f Makefile.friction` 构建 `friction_bench`。这三类是唯一正式构建应用。
- `application/gimbal_dual/GimbalTask` 组织 `DualRuntimeStep → DualGimbalStep`；`module/gimbal_servo` 计算角度 P/速度 PI、运动前馈及 Pitch 重力补偿；`module/dm_mit` / `module/dm_mit_drive` 实现电机协议和安全状态机。`bsp/dual_gimbal_port` 独占该应用的 CAN1/UART5。相机云台固件只接受 DT7 手动输入，视觉 UART 和 AUTO 档禁用。
- 用户于 2026-11-30 选定 LQR 状态反馈加 ESO 扰动补偿。上游版本 `3cf6338` 的两份 C 核心、头文件及仿真参数随 `module/gimbal_lqr_eso` 保存。主机入口为 `tools/gimbal/run_lqr_eso_simulation.py`。在 `gimbal_observe` 中，USB `lqr imu` 用同一 C 核心分析近期 32 帧 BMI088 板坐标姿态，只报告模型计算的峰值。`lqr` 保留固定样本自测。已验证主机采集和回包并编译 H723 固件，实板回包与电机闭环尚未验证。详见 `docs/gimbal/README.md`。
- BMI088 使用 SPI2 的独立 IMU 任务和 `module/imu_pipeline`；六轴 IMU 的 Yaw 会漂移，不能当绝对航向。实际 Pitch 姿态来源取决于传感器安装，必须验证。
- 用户计划按 `/home/hjj/Development/Embedded/damiao_pure - 副本` 的云台 IMU 方式安装，板卡随 Pitch 平台运动。参考工程 Pitch=X、Roll=Y，与本项目 Roll=X、Pitch=Y 不同；研究见 `docs/gimbal/imu-mount-reference.md`。候选轴映射不等于实物确认，不得照搬其 GM6020 参数或直接开启安装/输出许可。
- 三摩擦轮由 `application/friction_bench` 独立组织三个 DJI 电机速度 PI、遥控、参数与诊断；不能把速度就绪等同发射许可。
- 用户于 2026-12-03 明确授权在 `friction_bench` 临时接入 Pitch DM4310（CAN2 `ESC_ID=0x04`、`MASTER_ID=0x54`，1:1 直驱），复用 `module/gimbal_trajectory`、`module/gimbal_lqr_eso`、`module/dm_mit` / `dm_mit_drive`，由 DT7 右摇杆上下（`CH1`）速度控制枪管俯仰指向（`BENCH_ENABLE_FRICTION_PITCH=1`）。首版 `pitch_aim_config.h` 默认 `PITCH_AIM_ENABLE_OUTPUT=0` 且机械限位为 `0..0` 占位，仅允许通过 USB `pitch status` 只读实测零点与上下限位后再开启输出；不修改 `gimbal_dual`、`feeder_bench` 或现有摩擦轮按键。
- 用户于 2026-11-24 将拨弹盘电机从 DJI M3508 改为 **4310**；“4310”是用户给出的型号信息，厂商、具体版本和接口尚未确认。该机构已有独立主机控制/虚拟负载与离线许可核心，见 `docs/feeder/offline-control.md`；硬件计划见 `docs/feeder/hardware-plan.md`。不得套用旧选型或摩擦轮参数，也不因选型而新增正式构建目标或默认启动拨弹。各机构先独立验证，最后再联合。
- 云台和摩擦轮先独立开发、编译、调试和记录 USB 日志，最后再联合；用户未明确启动联合阶段前，不合并运行入口、控制命令或总线所有权。原生 USB CDC 用于分项排障和留证，云台查询不能使能、清故障、标定或绕过输出门槛。
- `application/` 负责业务/任务；`module/` 负责算法/协议；`bsp/` 负责硬件适配；`Core/`、`Drivers/`、`Middlewares/` 是 STM32 基础环境。算法和协议核心不得依赖 HAL 或具体 UART/CAN 实例。
- 控制循环由单一任务拥有；IRQ 只收集有时间戳的输入；状态只读快照。命令超时、限位、热故障、传输错误等必须失能并要求明确重新授权。
- 调参参数和模型需要记录单位、量纲、限幅、参考坐标和实际测量依据。测试、仿真、ARM 编译、实机跟踪是不同完成层级；不得混淆。
- 必须保留现有双轴 / 摩擦轮行为和测试，尽量在局部职责内修改。`pelican_bike.html` 是用户未跟踪文件，不得移动、覆盖或加入提交。

## Project Structure & Module Organization

This is STM32H723 embedded RoboMaster controller firmware built from a CubeMX-style layout. `Core/Inc` and `Core/Src` hold generated startup, peripheral, FreeRTOS, and interrupt code. Keep board support code in `bsp/<peripheral>/`, high-level robot behavior in `application/<feature>/`, and reusable device/control logic in `module/<domain>/`. Vendor code lives under `Drivers/`, `Middlewares/`, and `USB_DEVICE/`; avoid editing it unless regenerating or patching upstream code deliberately. Project metadata and linker configuration are in `Meta-Embedded-NG.ioc` and `STM32H723XG_FLASH.ld`. Module notes are usually stored beside code as `*.md`.

## Build, Test, and Development Commands

Build rules create their output directories with `mkdir -p`. Object, dependency and listing paths preserve source subdirectories to avoid basename collisions. Independent bench manifests live in `application/<bench>/build.mk`.

The firmware uses only `friction_bench`, `gimbal_observe`, and `gimbal_controlled` build profiles.

- `make` / `make -f Makefile.friction -j` builds friction; `make -f Makefile.gimbal -j` builds safe dual observation; `make -f Makefile.gimbal-control -j` builds dual controller with default hardware output disabled.
- `make -j`: selects `friction_bench`, with the same default VOFA/RTT command switches as `Makefile.friction`. Explicit `BENCH_DEFINES` overrides remain available through the root Makefile for isolated builds.
- `make clean`: removes the current variant's `build/<robot>/` directory (run per `ROBOT`).
- `make -j GCC_PATH=/path/to/gcc-arm-none-eabi/bin`: builds with a specific GNU Arm toolchain without changing `PATH`.

The application is selected at build time. New features should compose portable subsystems in the current application layer; do not re-introduce removed application variants. See `docs/architecture/control-system.md` for current ownership and migration contracts.

There is no repository-level flash target in the Makefile. Use the generated artifacts with the team debugger/programmer workflow.

## Coding Style & Naming Conventions

Use C with the existing firmware style: 4-space indentation, Doxygen file/function comments for public modules, and short inline comments for hardware-specific decisions. Prefer `static` for file-local helpers and state. Follow current names: macros in `UPPER_SNAKE_CASE`, config/data structs ending in `_s`, typedefs ending in `_t`, and init/control APIs like `ChassisInit()` or `DJIMotorControl()`. Keep each feature's `.c`, `.h`, and optional `.md` together in its module directory. Do not hand-edit generated CubeMX blocks unless the change is intentional and documented.

## Testing Guidelines

The unified entry is `python3 tests/verify_offline.py`. Focused tests live under `tests/vofa/`, `tests/speed_ready/`, `tests/friction_bench/`, `tests/gimbal_dual/`, `tests/virtual_gimbal/`, and `tests/imu/`; register new C test fixtures and their CTest commands in `tests/CMakeLists.txt`. The first three directories also provide `run_tests.ps1` accepting a host GCC path. Run tests relevant to behavior changes and compile the affected firmware variant. For behavior changes, document any hardware smoke test actually performed, including board role, connected buses, affected motors/sensors, and observed logs or telemetry. Explicitly distinguish mocked host verification from hardware validation. Add focused tests or simulation harnesses for portable control/protocol logic as needed.

## Commit & Pull Request Guidelines

- 用户授权在当前开发分支持续进行离线开发；每个验证通过的完整阶段及时提交并推送 `origin` 当前分支。保留历史，不强推，不上传用户无关文件、构建目录或原始设备日志。推送失败必须如实记录，不能把本地提交称为 GitHub 已同步。
- 项目长期约定以本文件及 `docs/development-status.md` 为可审查的仓库记忆；更新实施进度、验证证据和未确认项。已实现的离线扩展包括云台记录器/日志分析、配置检查、独立拨弹控制逻辑与仿真、视觉离线工具及离线发射许可；拨弹和许可模块不接入实机任务，不新增正式固件应用。

Recent history follows Conventional Commits: `feat:`, `fix:`, `chore:`, `doc:`, and `feat!:` for breaking changes. Keep commits scoped and mention tuned parameters or affected modules when relevant, for example `fix: update gimbal PID`. Pull requests should describe the change, list build/hardware validation, link issues when available, and call out CubeMX regeneration, linker changes, protocol changes, or calibration updates.

## Portable control boundaries

- `application/gimbal_control` and the maintained protocol/control modules compile as `portable_control` in `tests/CMakeLists.txt` without HAL/RTOS/vendor headers. Keep them instance-based and single-owner.
- `application/friction_bench/friction.c` uses `dji_speed_group` and `control_platform`; do not reach back into DJI/PID internals or add HAL/RTOS details there.
- Run `cmake -S tests -B build/host-tests`, build it and run `ctest --test-dir build/host-tests --output-on-failure` with a host toolchain. `tests/check_architecture.py` checks the maintained boundaries.
- Run affected firmware builds after edits to manifests/platform adapters. A shared root Makefile change requires all three maintained firmware profiles to build; do not recreate retired variants.
- `dual_gimbal_port` owns CAN1/UART5 in the dual application. `DjiSpeedGroupControl()` still flushes the legacy global DJI registry once per system motor task. Do not silently combine these into a multi-owner/shared-bus design.

## 离线扩展维护入口

- WaveLab 项目入口为 `tools/wavelab/start.sh`，复用电脑既有工具、不覆盖其源码；说明见 `docs/wavelab.md` 和 `docs/wavelab-autotune.md`。USB `param` 只提交 RAM 整组参数：摩擦轮 13 项、云台六增益，由各自任务应用并读回确认。查询/写入均不得使能、清故障或放宽硬件门槛；云台修改后要求新的健康回中 OFF。`tools/wavelab/autotune.py` 只运行明确标记的假设模型，不打开串口或把仿真推荐自动写到设备。以后实机搜索须另行实现有界试验契约，不能把本阶段界面/主机测试当作实机自动调参已完成。

- `docs/offline/extensions-20261023.md` / `.json` 保存本轮交付、真实测试数据与未验证范围。`tools/offline/extension_report.py` 重跑假设模型并生成报告；不能把高频跟踪无故障说成精度达标。
- 云台 `record` / `record <sequence>` 只读；首次健康输入后才允许故障自动冻结，不能用 USB 清故障/重授权。`BENCH_ENABLE_USB=0` 同时裁掉记录缓冲。
- `module/feeder_control` 和 `module/fire_permission` 仍只供离线；单索引许可必须对应 SINGLE 和同一事务 ID，不能转成连续拨弹。实机裁判预算、电调/总线适配仍待开发与确认。
- `module/shot_measurement` / `module/shot_tracker` 提供独立的双门测速与索引—光电通过关联，不进入正式固件；捕获时钟、传感器及迟到弹丸排空需实测。未确认出弹不能退款；数据恢复不能重新预留。契约见 `docs/feeder/shot-observation.md`。
- `tools/friction/analyze_log.py` 只分析已保存的原始 USB 日志，不连接设备/发送命令；质量问题必须保留，采样触限比例不能当精确时长。`tools/offline/measurement_report.py` 重跑合成测量证据，`verify_portable_arm.py` 只生成离线模块 ARM 对象。
- 摩擦轮 `scope` 使用 `module/friction_recorder`，正式 FrictionTask 拥有 256 条任务快照、故障后 64 条冻结；USB 关闭时裁掉 52,280 B 缓冲（schema=2）。`scope freeze` 只排队诊断冻结，不能停机、续租、重授权或清故障。`tools/friction/capture_scope.py` 默认只导出已冻结窗口，只有显式 --freeze 才请求冻结；不得把反馈时间戳变化当原始 CAN 帧数，详见 `docs/friction-scope.md`。

- 摩擦轮 scope schema=2 保存同一次反馈读取中的滤波前 RPM/电流、编码器、方向及有效/拒收回调累计数；PC 兼容 schema=1。计数是模 2^32 的驱动回调数，不是 CAN 总线丢帧计数；中间帧值不逐帧保存。异常长度/编码器值不刷新在线时间，恢复仍需显式 OFF。验证见 `docs/offline/friction-rx-20261024.md`。

- `module/bench_trial` / `module/fire_budget` 是离线有界试验和保守预留核心，不进入正式固件；试验完成/故障需新的健康 OFF 后再授权，账本 OFF/通信恢复不能退款或清在途预留。裁判规则、结算水位因果依据和持久化均未绑定实机，见 `docs/feeder/budget-ledger.md`。
- `tests/virtual_friction` 使用真实 FrictionTask/DJI PID/CAN 编解码，电机动力学和看门狗全部为假设值。`tools/friction/run_virtual_trials.py` 批量对比，`identify_model.py` 只读文件拟合模型比值，不自动调参；详见 `docs/friction-trials.md`。不能把无软件故障、模型拟合误差小或触限有界当成比赛性能通过。
