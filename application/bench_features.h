#ifndef BENCH_FEATURES_H
#define BENCH_FEATURES_H

/* 独立云台/摩擦轮工程的模块开关：1 开启，0 关闭，修改后重新编译。
 * 云台输出总开关和实机标定位于 gimbal_dual_config.h。
 * #ifndef 允许测试构建通过 -D 覆盖，不要在其他配置文件重复定义。 */

/* 两套 bench 共用的调试功能。 */
#ifndef BENCH_ENABLE_USB
#define BENCH_ENABLE_USB 1
#endif
#ifndef BENCH_ENABLE_BOARD_DIAGNOSTICS
#define BENCH_ENABLE_BOARD_DIAGNOSTICS 1
#endif
#ifndef BENCH_ENABLE_RTT_LOG
#define BENCH_ENABLE_RTT_LOG 1
#endif
#ifndef BENCH_ENABLE_EVENT_HISTORY
#define BENCH_ENABLE_EVENT_HISTORY 1
#endif

/* 仅独立双轴云台：仅启用的轴参与 CAN1 驱动与故障检查。 */
#ifndef BENCH_ENABLE_REMOTE
#define BENCH_ENABLE_REMOTE 1
#endif
#ifndef BENCH_ENABLE_YAW
#define BENCH_ENABLE_YAW 1
#endif
#ifndef BENCH_ENABLE_PITCH
#define BENCH_ENABLE_PITCH 1
#endif
/* DT7 S2 middle selects serial angle tracking when enabled. */
#ifndef BENCH_ENABLE_HOST_TRACK
#define BENCH_ENABLE_HOST_TRACK 0
#endif
#ifndef BENCH_ENABLE_VISION
#define BENCH_ENABLE_VISION 0
#endif
#if defined(ROBOT_GIMBAL_DUAL) && BENCH_ENABLE_VISION
#error "The camera gimbal firmware has no vision input."
#endif
#ifndef BENCH_ENABLE_IMU
#define BENCH_ENABLE_IMU 1
#endif
#ifndef BENCH_ENABLE_ATTITUDE
#define BENCH_ENABLE_ATTITUDE 1
#endif

/* 仅独立摩擦轮：总开关 + 三个独立电机开关。关闭轮无需填写 ID。
 * F1/F2/F3 编号不随开关变化；请求启动被关闭轮会拒绝整条命令。 */
#ifndef BENCH_ENABLE_FRICTION
#define BENCH_ENABLE_FRICTION 1
#endif
#ifndef BENCH_ENABLE_F1
#define BENCH_ENABLE_F1 1
#endif
#ifndef BENCH_ENABLE_F2
#define BENCH_ENABLE_F2 1
#endif
#ifndef BENCH_ENABLE_F3
#define BENCH_ENABLE_F3 1
#endif
#ifndef BENCH_ENABLE_SPEED_READY
#define BENCH_ENABLE_SPEED_READY 1
#endif
#ifndef BENCH_ENABLE_VOFA
#define BENCH_ENABLE_VOFA 0
#endif
#ifndef BENCH_ENABLE_RTT_COMMAND
#define BENCH_ENABLE_RTT_COMMAND 1
#endif
/* DT7/DR16 六档摩擦轮遥控。独立于云台 BENCH_ENABLE_REMOTE；
 * 开启时上电默认遥控，必须先收到 S1 停止再选择运行组。
 * 关闭时 USB 开启则默认 USB。source usb/remote 显式停机切换来源。 */
#ifndef BENCH_ENABLE_FRICTION_REMOTE
#define BENCH_ENABLE_FRICTION_REMOTE 1
#endif
/* 完整配置包导入/导出；不影响原有逐项 VOFA 调参，不自动写 Flash。 */
#ifndef BENCH_ENABLE_PARAMETERS
#define BENCH_ENABLE_PARAMETERS 1
#endif

/* 仅独立摩擦轮调试档：拨弹盘 4310 MIT 接入总开关。默认 0（不接入）。
 * 开启才注册 CAN2 的 feeder 实例并编译 FeederBenchTask；配置仍未确认时
 * fail-closed 保持输出禁用。不因该开关新增正式构建目标或默认启动拨弹。 */
#ifndef BENCH_ENABLE_FEEDER
#define BENCH_ENABLE_FEEDER 1
#endif

/* 仅独立摩擦轮调试档：临时接入 Pitch 4310 MIT（CAN2 0x04/0x54，右摇杆 CH1 控制枪管指向）。
 * 独立于云台应用的 BENCH_ENABLE_PITCH；默认 1 编译接入，物理输出由 pitch_aim_config.h 的
 * PITCH_AIM_ENABLE_OUTPUT=0 锁闭，待实测零点/限位后再开启。 */
#ifndef BENCH_ENABLE_FRICTION_PITCH
#define BENCH_ENABLE_FRICTION_PITCH 1
#endif

/* 仅独立摩擦轮：UART7（PE7=RX, PE8=TX）蓝牙串口控制台开关，与 USB CDC 双通道并行。
 * 用于远程故障排查、日志输出和控制台命令；不影响 gimbal_dual。 */
#ifndef BENCH_ENABLE_BT_UART7
#define BENCH_ENABLE_BT_UART7 1
#endif
#ifndef BT_UART7_BAUDRATE
#define BT_UART7_BAUDRATE 115200U
#endif

/* 独立双轴云台：USART10（PE2=RX, PE3=TX）蓝牙串口控制台开关；仅在
 * BENCH_ENABLE_HOST_TRACK=0 时独占 USART10，不影响 friction_bench。 */
#ifndef BENCH_ENABLE_GIMBAL_BT_USART10
#define BENCH_ENABLE_GIMBAL_BT_USART10 1
#endif
#ifndef BT_USART10_BAUDRATE
#define BT_USART10_BAUDRATE 115200U
#endif

/* 摩擦轮 USB 输出：1=故障诊断，2=供 AI 分析的运行日志。
 * 可用 USB 命令 log 1 / log 2 临时切换；不改变电机控制或 UART VOFA。 */
#ifndef BENCH_FRICTION_USB_LOG_MODE
#define BENCH_FRICTION_USB_LOG_MODE 1
#endif
#if BENCH_FRICTION_USB_LOG_MODE != 1 && BENCH_FRICTION_USB_LOG_MODE != 2
#error "Friction USB log mode must be 1 or 2"
#endif

/* 派生结果：不要手改。算法的硬件来源关闭时，不再运行该算法。 */
#define BENCH_ATTITUDE_ACTIVE (BENCH_ENABLE_IMU && BENCH_ENABLE_ATTITUDE)
#define BENCH_FRICTION_MASK (BENCH_ENABLE_FRICTION * \
    (BENCH_ENABLE_F1 | (BENCH_ENABLE_F2 << 1) | (BENCH_ENABLE_F3 << 2)))
#define BENCH_FRICTION_ACTIVE (BENCH_FRICTION_MASK != 0)
#define BENCH_SPEED_READY_ACTIVE (BENCH_FRICTION_ACTIVE && BENCH_ENABLE_SPEED_READY)
#define BENCH_FRICTION_REMOTE_ACTIVE (BENCH_FRICTION_ACTIVE && BENCH_ENABLE_FRICTION_REMOTE)
#define BENCH_FEEDER_ACTIVE (BENCH_ENABLE_FEEDER)
#define BENCH_FRICTION_PITCH_ACTIVE (BENCH_ENABLE_FRICTION_PITCH)
#if defined(ROBOT_FRICTION_BENCH)
#define BENCH_BT_UART7_ACTIVE (BENCH_ENABLE_BT_UART7)
#else
#define BENCH_BT_UART7_ACTIVE 0
#endif
#if defined(ROBOT_GIMBAL_DUAL)
#define BENCH_GIMBAL_BT_ACTIVE (BENCH_ENABLE_GIMBAL_BT_USART10 && !BENCH_ENABLE_HOST_TRACK)
#else
#define BENCH_GIMBAL_BT_ACTIVE 0
#endif

#define BENCH_BOOLEAN(value) ((value) == 0 || (value) == 1)
#if !BENCH_BOOLEAN(BENCH_ENABLE_USB) || !BENCH_BOOLEAN(BENCH_ENABLE_BOARD_DIAGNOSTICS) || \
    !BENCH_BOOLEAN(BENCH_ENABLE_RTT_LOG) || !BENCH_BOOLEAN(BENCH_ENABLE_EVENT_HISTORY) || \
    !BENCH_BOOLEAN(BENCH_ENABLE_REMOTE) || !BENCH_BOOLEAN(BENCH_ENABLE_YAW) || \
    !BENCH_BOOLEAN(BENCH_ENABLE_IMU) || !BENCH_BOOLEAN(BENCH_ENABLE_ATTITUDE) || \
    !BENCH_BOOLEAN(BENCH_ENABLE_PITCH) || !BENCH_BOOLEAN(BENCH_ENABLE_VISION) || !BENCH_BOOLEAN(BENCH_ENABLE_HOST_TRACK) || \
    !BENCH_BOOLEAN(BENCH_ENABLE_FRICTION) || !BENCH_BOOLEAN(BENCH_ENABLE_F1) || \
    !BENCH_BOOLEAN(BENCH_ENABLE_F2) || !BENCH_BOOLEAN(BENCH_ENABLE_F3) || \
    !BENCH_BOOLEAN(BENCH_ENABLE_SPEED_READY) || !BENCH_BOOLEAN(BENCH_ENABLE_VOFA) || \
    !BENCH_BOOLEAN(BENCH_ENABLE_RTT_COMMAND) || !BENCH_BOOLEAN(BENCH_ENABLE_PARAMETERS) || \
    !BENCH_BOOLEAN(BENCH_ENABLE_FRICTION_REMOTE) || !BENCH_BOOLEAN(BENCH_ENABLE_FEEDER) || \
    !BENCH_BOOLEAN(BENCH_ENABLE_FRICTION_PITCH) || !BENCH_BOOLEAN(BENCH_ENABLE_BT_UART7) || \
    !BENCH_BOOLEAN(BENCH_ENABLE_GIMBAL_BT_USART10)
#error "Bench module switches must be 0 or 1"
#endif
#undef BENCH_BOOLEAN

#endif
