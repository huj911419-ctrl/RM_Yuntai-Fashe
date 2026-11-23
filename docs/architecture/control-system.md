# 当前 RoboMaster 控制系统架构

本工程只提供两种应用业务：双轴云台与三电机摩擦轮。云台电机暂定，现有软件以 DM4310 为参考。两种应用以不同固件构建目标运行，不能在单片 MCU 上假设两套应用会自动同时启动。

拨弹盘的控制逻辑独立验证，尚未接入运行应用。电机选型见[独立硬件计划](../feeder/hardware-plan.md)。云台、摩擦轮和拨弹盘分别记录配置、验证后再联合。

## 云台

```text
CubeMX 初始化 / FreeRTOS
    ├─ IMU任务（SPI2 → BMI088 → 姿态快照）
    └─ 控制任务（约 2 ms）
          ├─ UART5 DBUS / 视觉UART / CAN1 IRQ 队列
          ├─ DualRuntimeStep（输入时效、驱动握手、单任务所有者）
          ├─ DualGimbalStep（模式、限位、目标参考）
          ├─ GimbalTrajectory（目标角度/速度/加减速）
          ├─ GimbalServo（角度 P、速度 PI、重力和运动前馈）
          └─ DmMitDrive / DmMit / DualPortSendBatch（MIT纯力矩与安全输出）
```

相关源码：`application/gimbal_dual/`、`application/gimbal_control/dual_gimbal.*`、`application/robot_cmd/`、`module/gimbal_*`、`module/dm_mit*`、`bsp/dual_gimbal_port/`。

构建：`make -f Makefile.gimbal`（安全观察）或 `make -f Makefile.gimbal-control`（待标定控制）；目前无真实硬件标定，两者默认禁止电机输出。

## 摩擦轮

`application/friction_bench/` 独立创建任务，复用 `module/motor/dji_speed_group`、`module/speed_ready` 等，对三个 DJI 电机做目标转速斜坡和速度 PI，支持 DBUS/USB/VOFA 调试与只读诊断。

构建：`make -f Makefile.friction`，也就是根目录普通 `make` 的默认目标。

## 代码层级

`application/` 管机器人功能，`module/` 管可复用控制算法/协议，`bsp/` 负责具体 STM32 外设；`Core/`、`Drivers/`、`Middlewares/` 提供启动、HAL 和 RTOS。

## 验证

`tests/` 与 `tools/gimbal/` 包括 host CTest、虚拟机器人和 ARM 固件验证。结果和剩余硬件标定依赖见 [双轴验收](../gimbal/validation.md) 和 [实物标定清单](../gimbal/commissioning.md)。
