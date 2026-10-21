# Meta-Embedded-NG

**第一次看代码：[整个工程怎样组织、怎样运行](从这里开始.md)。从目录分工、构建选择、启动流程和 FreeRTOS 任务开始。**

> 面向达妙 **DM-MC02（STM32H723VGT6）** 控制板的 RoboMaster 机器人电控固件。
> RoboMaster robot control firmware for the DaMiao **DM-MC02 (STM32H723VGT6)** board.

[![MCU](https://img.shields.io/badge/MCU-STM32H723VGT6-blue)](#)
[![Board](https://img.shields.io/badge/Board-DM--MC02-orange)](#)
[![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS-green)](#)
[![License](https://img.shields.io/badge/License-MIT-lightgrey)](#license--致谢--license--acknowledgements)

**[简体中文](#简体中文) | [English](#english)**

当前独立控制扩展：
[云台 Yaw](application/gimbal_bench/README.md) ·
[双轴 DM4310 开发与验证](docs/gimbal/README.md) ·
[板载姿态反馈](application/gimbal_bench/IMU.md) ·
[三摩擦轮](application/friction_bench/README.md) ·
[USB 硬件诊断](application/diagnostics/README.md) ·
[运行记录与角度控制准备](application/runtime/README.md) ·
[结构与控制路线](docs/architecture/control-system.md) ·
[主机测试](tests/README.md) ·
[逐层验证方案](docs/verification/offline-validation.md)。云台与摩擦轮使用独立入口。旧哨兵应用已移除，默认构建三摩擦轮固件；旧步兵仍可单独选择。


---

## 简体中文

### 项目简介

**Meta-Embedded-NG** 是一套用于 RoboMaster 比赛机器人的嵌入式电控固件。它在湖南大学跃鹿战队开源框架 [`basic_framework`](https://github.com/HNUYueLuRM/basic_framework) 的基础上做了大量修改，将原本面向 STM32F407（大疆 C 板）的代码移植并适配到了基于 **STM32H723** 的 **达妙 DM-MC02** 控制板。

项目沿用了原框架优秀的设计思想：

- **三层分层架构** —— `bsp`（板级支持）→ `module`（可复用算法与设备驱动）→ `application`（机器人行为）。
- **消息中心（Message Center）发布-订阅** —— 各应用之间不直接相互包含，而是通过话题（topic）解耦通信。
- **离线守护（Daemon）** —— 统一监控各模块心跳，掉线时触发回调以进入安全状态。

### 硬件平台

| 项目 | 说明 |
| --- | --- |
| 主控 MCU | STM32H723VGT6（Cortex-M7，最高 550 MHz，1 MB Flash） |
| 控制板 | 达妙 DM-MC02 |
| 板载 IMU | BMI088（SPI 接口，含温度补偿与在线标定） |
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

核心三层架构、消息中心设计与代码规范保持不变。

### 目录结构

```
Meta-Embedded-NG/
├── application/      # 独立摩擦轮、独立云台、诊断，以及旧步兵与其业务模块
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

- **application/**：`friction_bench`（独立三摩擦轮）、`gimbal_bench`（独立云台）各自组织入口、任务和配置，复用命令、诊断与运行记录模块。旧 `infantry`（步兵）及其 `chassis`、`gimbal`、`shoot`、`cmd` 业务模块保留，消息契约与参数选择器见 `application/robot_def.h`。应用在构建时经 `make ROBOT=<robot>` 选择。
- **module/**：电机驱动（`motor/`：DJI、DM、XM、舵机、步进）、`algorithm`（PID、卡尔曼滤波、LQR、EKF 姿态解算、CRC）、`message_center`、`daemon`、`BMI088`、`imu`、`encoder`、`can_comm`（多板 CAN 通信）、`super_cap`（超级电容）、`referee`（裁判系统/UI）、`remote`（DT7 遥控）、`master_machine`、`standard_cmd`、`unicomm`、`alarm`。
- **bsp/**：`can`、`usart`、`spi`、`iic`、`pwm`、`adc`、`gpio`、`log`、`usb`、`flash`、`dwt`。
- **FreeRTOS 任务**：INS 姿态解算（约 1 kHz）、电机控制、系统监控、机器人主逻辑等并行运行。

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
make -f Makefile.gimbal-legacy -j  # 旧单轴速度回退，输出 build/gimbal_bench/
make -j ROBOT=infantry         # 旧步兵，输出 build/infantry/

# 清理当前机器人的 build/<robot>/ 目录
make clean

# 指定工具链路径而不修改 PATH
make -j ROBOT=infantry GCC_PATH=/path/to/gcc-arm-none-eabi/bin
```

> 每种机器人各自编译到独立的 `build/<robot>/` 子目录，切换机器人无需先 `make clean`。

同一目录切换编译宏、优化选项或工具路径时，Make 会自动重建受影响产物；链接脚本变化会触发重新链接。配置不变时保持增量构建。并行构建不同配置应使用不同的 `BUILD_DIR`，详见 [模块开关](docs/architecture/module-switches.md)。

> 仓库未提供烧录目标（flash target）。请使用团队的调试器/烧录器（如 OpenOCD + CMSIS-DAP、Ozone 等）将生成的 `.hex`/`.bin` 烧录到板子。

### 配置说明

- **应用在构建时选择**：支持 `ROBOT=friction_bench|gimbal_observe|gimbal_controlled|gimbal_bench|infantry`，编译对应入口；两个双轴版本共用 `application/gimbal_dual/`。
- 独立应用的模块开关在 `application/bench_features.h`，硬件和控制参数在各自的 `*_config.h`。旧步兵使用 `application/robot_def.h` 的消息契约和 `application/infantry/infantry_def.h` 的物理参数。
- 新增独立应用：在 `application/<new>/` 编写入口、任务、配置和 `build.mk`，并在根 Makefile 增加选择分支。可参考两个 bench 的组合方式，复用已有子系统接口。
- BMI088 支持上电在线标定，标定相关参数见 `module/BMI088/bmi088.md`。

### 代码规范与贡献

详见 [`AGENTS.md`](AGENTS.md)。要点：

- 遵循 Conventional Commits：`feat:`、`fix:`、`chore:`、`doc:`、`feat!:`（破坏性变更）。
- C 代码 4 空格缩进；宏 `UPPER_SNAKE_CASE`，配置结构体以 `_s` 结尾，typedef 以 `_t` 结尾，初始化/控制 API 形如 `ChassisInit()`、`DJIMotorControl()`。
- CAN/串口等协议结构体使用 `#pragma pack(1)`。
- 每次改动至少保证 `make` 通过；行为变更请记录硬件验证情况。
- 不要手动修改 CubeMX 生成块，除非是有意且记录在案的改动。

### License & 致谢

本项目以 **MIT License** 发布，Copyright (c) 2025 Meta-Team，详见 [`LICENSE`](LICENSE)。

衷心感谢 **湖南大学 RoboMaster 跃鹿战队** 开源的 [`basic_framework`](https://github.com/HNUYueLuRM/basic_framework)（MIT，Copyright (c) 2022 NeoZng / Even），本项目在其基础上开发。

---

## English

### Overview

**Meta-Embedded-NG** is embedded control firmware for RoboMaster competition robots. It is heavily modified from the Hunan University YueLu Team's open-source [`basic_framework`](https://github.com/HNUYueLuRM/basic_framework), porting and adapting code originally targeting the STM32F407 (DJI C-board) to the **STM32H723**-based **DaMiao DM-MC02** control board.

The project keeps the original framework's core design ideas:

- **Three-layer architecture** — `bsp` (board support) → `module` (reusable algorithms & device drivers) → `application` (robot behavior).
- **Message Center pub-sub** — applications never include each other directly; they communicate through decoupled topics.
- **Daemon offline watchdog** — monitors module heartbeats and triggers a callback to enter a safe state on timeout.

### Hardware

| Item | Detail |
| --- | --- |
| MCU | STM32H723VGT6 (Cortex-M7, up to 550 MHz, 1 MB Flash) |
| Board | DaMiao DM-MC02 |
| Onboard IMU | BMI088 (SPI, with temperature compensation & online calibration) |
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

The core three-layer architecture, Message Center design, and coding conventions are unchanged.

### Project Structure

```
Meta-Embedded-NG/
├── application/      # Independent friction/yaw apps, diagnostics, and legacy infantry modules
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

- **application/**: `friction_bench` and `gimbal_bench` own their entry points, tasks and configuration, sharing command, diagnostic and runtime components. Legacy `infantry` and its `chassis`, `gimbal`, `shoot` and `cmd` modules remain available; their message contracts and parameter selector live in `application/robot_def.h`. Select an application with `make ROBOT=<robot>`. The legacy sentry application has been removed; the default is now the friction bench.
- **module/**: motor drivers (`motor/`: DJI, DM, XM, servo, stepper), `algorithm` (PID, Kalman filter, LQR, EKF attitude solver, CRC), `message_center`, `daemon`, `BMI088`, `imu`, `encoder`, `can_comm` (multi-board CAN), `super_cap`, `referee` (referee system / UI), `remote` (DT7 receiver), `master_machine`, `standard_cmd`, `unicomm`, `alarm`.
- **bsp/**: `can`, `usart`, `spi`, `iic`, `pwm`, `adc`, `gpio`, `log`, `usb`, `flash`, `dwt`.
- **FreeRTOS tasks**: INS attitude estimation (~1 kHz), motor control, system monitoring, and the main robot logic run concurrently.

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
make -f Makefile.gimbal-legacy -j  # legacy yaw velocity fallback
make -j ROBOT=infantry         # legacy infantry, artifacts in build/infantry/

# Clean the current variant's build/<robot>/ directory
make clean

# Use a specific toolchain without changing PATH
make -j ROBOT=infantry GCC_PATH=/path/to/gcc-arm-none-eabi/bin
```

> Each robot compiles into its own `build/<robot>/` subdirectory, so switching robots needs no `make clean`.

Changes to build flags or tool paths automatically rebuild affected outputs; linker-script changes trigger relinking. Unchanged configurations remain incremental. Use separate `BUILD_DIR` values for concurrent builds with different configurations; clean after replacing a toolchain or prebuilt library in place.

> There is no flash target in the Makefile. Use your team's debugger/programmer (e.g. OpenOCD + CMSIS-DAP, Ozone) to flash the generated `.hex`/`.bin` to the board.

### Configuration

- **Select an application at build time** with `ROBOT=friction_bench|gimbal_observe|gimbal_controlled|gimbal_bench|infantry`; the two dual-axis profiles share `application/gimbal_dual/`, while other entries live in `application/<robot>/`.
- Bench feature switches live in `application/bench_features.h`, with hardware/control parameters in each application's `*_config.h`. Legacy infantry uses the contracts in `application/robot_def.h` and parameters in `application/infantry/infantry_def.h`.
- Adding an independent application: create its entry, tasks, configuration and `build.mk` under `application/<new>/`, then add a selection branch to the root Makefile. Use the bench manifests as composition examples and reuse existing subsystem interfaces.
- BMI088 supports power-on online calibration; see `module/BMI088/bmi088.md` for parameters.

### Conventions & Contributing

See [`AGENTS.md`](AGENTS.md). Highlights:

- Follow Conventional Commits: `feat:`, `fix:`, `chore:`, `doc:`, `feat!:` (breaking change).
- 4-space indentation; macros `UPPER_SNAKE_CASE`, config structs end in `_s`, typedefs end in `_t`, init/control APIs like `ChassisInit()` / `DJIMotorControl()`.
- Use `#pragma pack(1)` for CAN/serial protocol structs.
- A clean `make` is the minimum verification for every change; document hardware validation for behavior changes.
- Do not hand-edit generated CubeMX blocks unless the change is intentional and documented.

### License & Acknowledgements

Released under the **MIT License**, Copyright (c) 2025 Meta-Team. See [`LICENSE`](LICENSE).

Sincere thanks to the **Hunan University RoboMaster YueLu Team** for the open-source [`basic_framework`](https://github.com/HNUYueLuRM/basic_framework) (MIT, Copyright (c) 2022 NeoZng / Even), on which this project is built.
