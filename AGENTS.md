# Repository Guidelines

## 当前项目目标与约束

本仓库正式应用只保留：**双轴 DM4310 云台**（安全观察和待标定控制）以及**三摩擦轮控制**。不再建立与维护废弃的旧机器人应用、专属命令或构建目标。通用硬件驱动和可复用算法可以保留，不允许再次把废弃应用默认编进新固件。

- 主控目标为 DM-MC02 / STM32H723VGT6、BMI088；两轴 DM4310 计划共用 CAN1，UART5 用于 DBUS。电机精确后缀、固件、CAN ID、传动比、限位、转矩和 IMU 安装方向均须实物确认；目前用户没有实物。
- 本阶段只进行主机测试、虚拟电机仿真和 ARM 编译；不烧录、不使能实机、不猜测硬件配置。配置未完成时默认拒绝输出。
- `make -f Makefile.gimbal` 构建 `gimbal_observe`：CAN TX 编译禁止。`make -f Makefile.gimbal-control` 构建 `gimbal_controlled`：未标定配置同样禁止输出。`make` / `make -f Makefile.friction` 构建 `friction_bench`。这三类是唯一正式构建应用。
- `application/gimbal_dual/GimbalTask` 组织 `DualRuntimeStep → DualGimbalStep`；`module/gimbal_servo` 计算角度 P/速度 PI、运动前馈及 Pitch 重力补偿；`module/dm_mit` / `module/dm_mit_drive` 实现电机协议和安全状态机。`bsp/dual_gimbal_port` 独占该应用的 CAN1/UART5 及待绑定视觉 UART。
- BMI088 使用 SPI2 的独立 IMU 任务和 `module/imu_pipeline`；六轴 IMU 的 Yaw 会漂移，不能当绝对航向。实际 Pitch 姿态来源取决于传感器安装，必须验证。
- 用户计划按 `/home/hjj/Development/Embedded/damiao_pure - 副本` 的云台 IMU 方式安装，板卡随 Pitch 平台运动。参考工程 Pitch=X、Roll=Y，与本项目 Roll=X、Pitch=Y 不同；研究见 `docs/gimbal/imu-mount-reference.md`。候选轴映射不等于实物确认，不得照搬其 GM6020 参数或直接开启安装/输出许可。
- 三摩擦轮由 `application/friction_bench` 独立组织三个 DJI 电机速度 PI、遥控、参数与诊断；不能把速度就绪等同发射许可。
- 用户已选择 DJI M3508 作为后续拨弹盘电机。该机构目前仅记录硬件计划，见 `docs/feeder/hardware-plan.md`；电调、减速箱、总传动比、CAN/ID 和方向尚未确认。不得套用摩擦轮去减速箱直驱参数，也不因选型而新增正式构建目标或默认启动拨弹。各机构先独立验证，最后再联合。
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

The application is selected at build time. New features should compose portable subsystems in the current application layer; do not re-introduce removed application variants. Add a Makefile selection branch pointing to that manifest. See `docs/architecture/control-system.md` for current ownership and migration contracts.

There is no repository-level flash target in the Makefile. Use the generated artifacts with the team debugger/programmer workflow.

## Coding Style & Naming Conventions

Use C with the existing firmware style: 4-space indentation, Doxygen file/function comments for public modules, and short inline comments for hardware-specific decisions. Prefer `static` for file-local helpers and state. Follow current names: macros in `UPPER_SNAKE_CASE`, config/data structs ending in `_s`, typedefs ending in `_t`, and init/control APIs like `ChassisInit()` or `DJIMotorControl()`. Keep each feature's `.c`, `.h`, and optional `.md` together in its module directory. Do not hand-edit generated CubeMX blocks unless the change is intentional and documented.

## Testing Guidelines

Focused host tests are available under `tests/vofa/`, `tests/speed_ready/`, `tests/friction_bench/`, and `tests/gimbal/`; each has a `run_tests.ps1` accepting a host GCC path. Run tests relevant to behavior changes and compile the affected firmware variant. For behavior changes, document any hardware smoke test actually performed, including board role, connected buses, affected motors/sensors, and observed logs or telemetry. Explicitly distinguish mocked host verification from hardware validation. Add focused tests or simulation harnesses for portable control/protocol logic as needed.

## Commit & Pull Request Guidelines

Recent history follows Conventional Commits: `feat:`, `fix:`, `chore:`, `doc:`, and `feat!:` for breaking changes. Keep commits scoped and mention tuned parameters or affected modules when relevant, for example `fix: update gimbal PID`. Pull requests should describe the change, list build/hardware validation, link issues when available, and call out CubeMX regeneration, linker changes, protocol changes, or calibration updates.

## Portable control boundaries

- `application/gimbal_control` and the maintained protocol/control modules compile as `portable_control` in `tests/CMakeLists.txt` without HAL/RTOS/vendor headers. Keep them instance-based and single-owner.
- `application/friction_bench/friction.c` uses `dji_speed_group` and `control_platform`; do not reach back into DJI/PID internals or add HAL/RTOS details there.
- Run `cmake -S tests -B build/host-tests`, build it and run `ctest --test-dir build/host-tests --output-on-failure` with a host toolchain. `tests/check_architecture.py` checks the maintained boundaries.
- Run affected firmware builds after edits to manifests/platform adapters. A shared root Makefile change also requires legacy variant build checks.
- `dual_gimbal_port` owns CAN1/UART5 in the dual application. `DjiSpeedGroupControl()` still flushes the legacy global DJI registry once per system motor task. Do not silently combine these into a multi-owner/shared-bus design.
