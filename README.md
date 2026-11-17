# Meta-Embedded-NG

**第一次看代码：[整个工程怎样组织、怎样运行](从这里开始.md)。从双轴云台、摩擦轮、编译选择和 FreeRTOS 任务开始。**

> 面向达妙 **DM-MC02（STM32H723VGT6）** 控制板的 RoboMaster 机器人电控固件。
> RoboMaster robot control firmware for the DaMiao **DM-MC02 (STM32H723VGT6)** board.

[![MCU](https://img.shields.io/badge/MCU-STM32H723VGT6-blue)](#)
[![Board](https://img.shields.io/badge/Board-DM--MC02-orange)](#)
[![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS-green)](#)
[![License](https://img.shields.io/badge/License-MIT-lightgrey)](#license--致谢--license--acknowledgements)

**[简体中文](#简体中文) | [English](#english)**

当前独立控制扩展：
[双轴 DM4310 开发与验证](docs/gimbal/README.md) ·
[板载姿态反馈](application/gimbal_dual/gimbal_imu.h) ·
[三摩擦轮](application/friction_bench/README.md) ·
[USB 硬件诊断](application/diagnostics/README.md) ·
[WaveLab 参数与离线调参](docs/wavelab.md) ·
[运行事件与控制周期](application/runtime/README.md) ·
[结构与控制路线](docs/architecture/control-system.md) ·
[主机测试](tests/README.md) ·
[软件验证记录](docs/gimbal/validation.md)。云台与摩擦轮使用独立入口，默认构建三摩擦轮固件。


---

## 简体中文

### 项目简介

**Meta-Embedded-NG** 是一套用于 RoboMaster 比赛机器人的嵌入式电控固件。它在湖南大学跃鹿战队开源框架 [`basic_framework`](https://github.com/HNUYueLuRM/basic_framework) 的基础上做了大量修改，将原本面向 STM32F407（大疆 C 板）的代码移植并适配到了基于 **STM32H723** 的 **达妙 DM-MC02** 控制板。

当前正式应用采用以下组织方式：

- **三层分层架构** —— `bsp`（板级支持）→ `module`（可复用算法与设备驱动）→ `application`（机器人行为）。
- **单任务控制所有权** —— 输入在 IRQ 中带时间戳入队，由对应控制任务统一消费；跨任务只读取一致状态快照。
- **显式故障与授权** —— 控制任务检查命令/反馈时效、限位和传输错误，故障撤销输出，数据恢复后仍需明确重新授权。

### 硬件平台

| 项目 | 说明 |
| --- | --- |
| 主控 MCU | STM32H723VGT6（Cortex-M7，最高 550 MHz，1 MB Flash） |
| 控制板 | 达妙 DM-MC02 |
| 板载 IMU | BMI088（SPI2；启动静止陀螺零偏校准、六轴相对姿态；温漂补偿待实现） |
| 链接脚本 | `STM32H723XG_FLASH.ld` |
| RTOS | FreeRTOS |

### 与 basic_framework 的差异

本项目是对 `basic_framework` 的**深度移植与裁剪**，主要区别如下：

| 方面 | basic_framework | Meta-Embedded-NG |
| --- | --- | --- |
| 主控 / 控制板 | STM32F407（大疆 C 板） | STM32H723（DM-MC02） |
| 模块目录名 | `modules/` | `module/` |
| 电机驱动 | DJI / DM / HT / LK / 舵机 / 步进 | DJI / DM / 舵机 / 步进 / **XM（新增）**，移除 HT、LK |
| 传感器/外设模块 | 含 IST8310 磁力计、OLED、蓝牙、TFminiPlus 激光雷达 | 已移除上述模块 |
| 裁判系统 | 原版 | 修复了裁判系统协议与任务 |

保留三层架构和可复用模块。消息中心、Daemon、旧 INS 等保留代码不代表已接入当前正式应用，实际编译范围以应用 `build.mk` 为准。

### 目录结构

```
Meta-Embedded-NG/
├── application/      # 双轴云台、三摩擦轮、诊断、参数与控制逻辑
├── module/           # 可复用算法与设备驱动（电机、IMU、消息中心等）
├── bsp/              # 板级支持包，封装 STM32H7 片上外设
├── Core/             # CubeMX 生成的外设/FreeRTOS/中断代码（Inc + Src）
├── Drivers/          # STM32H7xx HAL 与 CMSIS（厂商代码）
├── Middlewares/      # FreeRTOS、USB 设备库、CMSIS-DSP、SEGGER RTT
├── USB_DEVICE/       # USB 设备中间件（App + Target）
├── Makefile          # arm-none-eabi-gcc 构建脚本
├── Meta-Embedded-NG.ioc   # CubeMX 工程文件
└── STM32H723XG_FLASH.ld   # 链接脚本
```

### 软件架构

- **application/**：当前保留双轴云台 `gimbal_dual`、摩擦轮 `friction_bench`、通用命令/控制/诊断和参数管理；编译时只选择一套应用。
- **module/**：电机驱动（`motor/`：DJI、DM、XM、舵机、步进）、`algorithm`（PID、卡尔曼滤波、LQR、EKF 姿态解算、CRC）、`message_center`、`daemon`、`BMI088`、`imu`、`encoder`、`can_comm`（多板 CAN 通信）、`super_cap`（超级电容）、`referee`（裁判系统/UI）、`remote`（DT7 遥控）、`master_machine`、`standard_cmd`、`unicomm`、`alarm`。
- **bsp/**：`can`、`usart`、`spi`、`iic`、`pwm`、`adc`、`gpio`、`log`、`usb`、`flash`、`dwt`。
- **FreeRTOS 任务**：云台控制与 BMI088/姿态各 2 ms；独立摩擦轮控制 1 ms；USB 诊断以较低优先级读取快照。两种应用分别构建。

各子模块旁通常附带 `*.md` 说明文档（如 `module/message_center/message_center.md`、`module/motor/DJImotor/dji_motor.md`、`module/BMI088/bmi088.md`），开发前建议先阅读。

### 环境与构建

依赖 **GNU Arm Embedded 工具链**（`arm-none-eabi-gcc`）。

构建规则会自动创建输出目录。每个应用分别生成 `.elf`、`.hex`、`.bin` 和 `.map`。

```bash
# 按应用构建（ROBOT 默认为 friction_bench）
# -j 启用并行编译；可用 -j<N> 限制并发数，如 -j8
make -j                       # 三摩擦轮，输出 build/friction_bench/
make -f Makefile.friction -j   # 显式选择三摩擦轮，默认配置同上
make -f Makefile.gimbal -j     # 双轴安全观察，输出 build/gimbal_observe/
make -f Makefile.gimbal-control -j # 双轴待标定控制，默认禁止输出

# 清理当前机器人的 build/<robot>/ 目录
make clean

# 指定工具链路径而不修改 PATH
make -f Makefile.gimbal -j8 GCC_PATH=/path/to/arm-toolchain/bin
```

> 每种机器人各自编译到独立的 `build/<robot>/` 子目录，切换机器人无需先 `make clean`。

同一目录切换编译宏、优化选项或工具路径时，Make 会自动重建受影响产物；链接脚本变化会触发重新链接。配置不变时保持增量构建。并行构建不同配置应使用不同的 `BUILD_DIR`，详见 [模块开关](docs/architecture/module-switches.md)。

> 当前阶段只进行离线测试和 ARM 编译，不烧录或连接电机。仓库没有烧录目标；后续实板验证按 [标定清单](docs/gimbal/commissioning.md) 独立开展。

### 配置说明

- **应用在构建时选择**：支持 `ROBOT=friction_bench|gimbal_observe|gimbal_controlled`，编译对应入口；两个双轴版本共用 `application/gimbal_dual/`。
- 独立应用的模块开关在 `application/bench_features.h`，双轴硬件标定入口在 `application/gimbal_dual/hardware_config.c`。
- 仅维护上述三种正式构建。新增功能通过现有应用和可复用子系统组合；[M3508 拨弹盘](docs/feeder/hardware-plan.md) 当前只记录硬件计划，最后再与云台/摩擦轮联合。
- 当前 BMI088 使用 `module/bmi088_sensor`、`module/imu_pipeline`、`module/attitude`；配置见 `application/gimbal_dual/gimbal_imu_config.h`，轴向仍需按 [安装研究](docs/gimbal/imu-mount-reference.md) 实物确认。

### 代码规范与贡献

详见 [`AGENTS.md`](AGENTS.md)。要点：

- 遵循 Conventional Commits：`feat:`、`fix:`、`chore:`、`doc:`、`feat!:`（破坏性变更）。
- C 代码 4 空格缩进；宏 `UPPER_SNAKE_CASE`，配置结构体以 `_s` 结尾，typedef 以 `_t` 结尾，初始化/控制 API 形如 `ChassisInit()`、`DJIMotorControl()`。
- 协议使用显式编解码，记录字节序、单位和长度，避免把 C 结构体布局直接当作线格式。
- 运行相关主机回归和受影响固件编译；将离线验证与实际完成的硬件验证分别记录。
- 不要手动修改 CubeMX 生成块，除非是有意且记录在案的改动。

### License & 致谢

本项目以 **MIT License** 发布，Copyright (c) 2025 Meta-Team，详见 [`LICENSE`](LICENSE)。

衷心感谢 **湖南大学 RoboMaster 跃鹿战队** 开源的 [`basic_framework`](https://github.com/HNUYueLuRM/basic_framework)（MIT，Copyright (c) 2022 NeoZng / Even），本项目在其基础上开发。

---

## English

### Overview

**Meta-Embedded-NG** is embedded control firmware for RoboMaster competition robots. It is heavily modified from the Hunan University YueLu Team's open-source [`basic_framework`](https://github.com/HNUYueLuRM/basic_framework), porting and adapting code originally targeting the STM32F407 (DJI C-board) to the **STM32H723**-based **DaMiao DM-MC02** control board.

The maintained applications use these control boundaries:

- **Three-layer architecture** — `bsp` (board support) → `module` (reusable algorithms & device drivers) → `application` (robot behavior).
- **One control-task owner** — IRQ handlers enqueue timestamped inputs; control tasks consume them and publish consistent snapshots.
- **Explicit faults and authorization** — stale commands/feedback, limits and transport faults revoke output; recovery requires a new explicit authorization.

### Hardware

| Item | Detail |
| --- | --- |
| MCU | STM32H723VGT6 (Cortex-M7, up to 550 MHz, 1 MB Flash) |
| Board | DaMiao DM-MC02 |
| Onboard IMU | BMI088 (SPI2; startup stationary gyro calibration and relative six-axis attitude; no temperature-drift compensation yet) |
| Linker script | `STM32H723XG_FLASH.ld` |
| RTOS | FreeRTOS |

### Differences from basic_framework

This project is a **deep port and trim** of `basic_framework`. Key differences:

| Aspect | basic_framework | Meta-Embedded-NG |
| --- | --- | --- |
| MCU / board | STM32F407 (DJI C-board) | STM32H723 (DM-MC02) |
| Modules folder | `modules/` | `module/` |
| Motor drivers | DJI / DM / HT / LK / servo / stepper | DJI / DM / servo / stepper / **XM (new)**; HT & LK removed |
| Sensor/peripheral modules | Includes IST8310 magnetometer, OLED, Bluetooth, TFminiPlus LiDAR | These modules removed |
| Referee system | Original | Referee protocol & task fixed |

The three-layer architecture and reusable modules remain. Retained Message Center, Daemon and old INS code are not the active application composition; see each application build.mk.

### Project Structure

```
Meta-Embedded-NG/
├── application/      # Dual-axis gimbal, friction wheels, diagnostics and parameters
├── module/           # Reusable algorithms & device drivers (motors, IMU, message center...)
├── bsp/              # Board support package wrapping STM32H7 on-chip peripherals
├── Core/             # CubeMX-generated peripheral/FreeRTOS/interrupt code (Inc + Src)
├── Drivers/          # STM32H7xx HAL & CMSIS (vendor code)
├── Middlewares/      # FreeRTOS, USB device library, CMSIS-DSP, SEGGER RTT
├── USB_DEVICE/       # USB device middleware (App + Target)
├── Makefile          # arm-none-eabi-gcc build script
├── Meta-Embedded-NG.ioc   # CubeMX project file
└── STM32H723XG_FLASH.ld   # Linker script
```

### Architecture

- **application/**: Active applications are dual-axis gimbal and three-wheel friction control, with shared command, control, diagnostics and parameter services.
- **module/**: motor drivers (`motor/`: DJI, DM, XM, servo, stepper), `algorithm` (PID, Kalman filter, LQR, EKF attitude solver, CRC), `message_center`, `daemon`, `BMI088`, `imu`, `encoder`, `can_comm` (multi-board CAN), `super_cap`, `referee` (referee system / UI), `remote` (DT7 receiver), `master_machine`, `standard_cmd`, `unicomm`, `alarm`.
- **bsp/**: `can`, `usart`, `spi`, `iic`, `pwm`, `adc`, `gpio`, `log`, `usb`, `flash`, `dwt`.
- **FreeRTOS tasks**: dual control and BMI088/attitude each run every 2 ms; the separate friction application controls motors every 1 ms. Lower-priority USB diagnostics consume snapshots.

Most submodules ship with a companion `*.md` doc (e.g. `module/message_center/message_center.md`, `module/motor/DJImotor/dji_motor.md`, `module/BMI088/bmi088.md`) — read them before diving in.

### Build

Requires the **GNU Arm Embedded toolchain** (`arm-none-eabi-gcc`).

Build rules create output directories automatically. Each application produces `.elf`, `.hex`, `.bin` and `.map` artifacts.

```bash
# Build per application (ROBOT defaults to friction_bench)
# -j enables parallel compilation; pass -j<N> to cap the job count, e.g. -j8
make -j                       # friction bench, artifacts in build/friction_bench/
make -f Makefile.friction -j   # explicit friction entry, same default configuration
make -f Makefile.gimbal -j     # dual-axis safe observation, build/gimbal_observe/
make -f Makefile.gimbal-control -j # uncommissioned dual control; output disabled

# Clean the current variant's build/<robot>/ directory
make clean

# Use a specific toolchain without changing PATH
make -f Makefile.gimbal -j8 GCC_PATH=/path/to/arm-toolchain/bin
```

> Each robot compiles into its own `build/<robot>/` subdirectory, so switching robots needs no `make clean`.

Changes to build flags or tool paths automatically rebuild affected outputs; linker-script changes trigger relinking. Unchanged configurations remain incremental. Use separate `BUILD_DIR` values for concurrent builds with different configurations; clean after replacing a toolchain or prebuilt library in place.

> This stage performs offline tests and ARM builds only. No flashing or motor connection. Future hardware work follows the [commissioning checklist](docs/gimbal/commissioning.md).

### Configuration

- **Select an application at build time** with `ROBOT=friction_bench|gimbal_observe|gimbal_controlled`; the two dual-axis profiles share `application/gimbal_dual/`, while other entries live in `application/<robot>/`.
- Bench feature switches live in `application/bench_features.h`; actual gimbal commissioning is deliberately disabled until hardware is verified.
- Maintain only these three firmware profiles. Compose new functionality through existing application and portable subsystem interfaces; the [M3508 feeder](docs/feeder/hardware-plan.md) remains a hardware plan for later independent validation.
- The active BMI088 pipeline uses `bmi088_sensor`, `imu_pipeline` and `attitude`. Configuration lives in `application/gimbal_dual/gimbal_imu_config.h`; mounting still needs physical confirmation.

### Conventions & Contributing

See [`AGENTS.md`](AGENTS.md). Highlights:

- Follow Conventional Commits: `feat:`, `fix:`, `chore:`, `doc:`, `feat!:` (breaking change).
- 4-space indentation; macros `UPPER_SNAKE_CASE`, config structs end in `_s`, typedefs end in `_t`, init/control APIs like `ChassisInit()` / `DJIMotorControl()`.
- Use explicit protocol encoding/decoding with documented byte order, units and length; avoid relying on C struct layout.
- Run relevant host tests and affected firmware builds; record offline and actual hardware validation separately.
- Do not hand-edit generated CubeMX blocks unless the change is intentional and documented.

### License & Acknowledgements

Released under the **MIT License**, Copyright (c) 2025 Meta-Team. See [`LICENSE`](LICENSE).

Sincere thanks to the **Hunan University RoboMaster YueLu Team** for the open-source [`basic_framework`](https://github.com/HNUYueLuRM/basic_framework) (MIT, Copyright (c) 2022 NeoZng / Even), on which this project is built.

离线开发工具、USB 故障记录、独立拨弹/许可核心及视觉回放的最新验证见 [2026-10-23 离线扩展报告](docs/offline/extensions-20261023.md)。假设模型与实物验收分开；云台/摩擦轮仍为独立应用。
