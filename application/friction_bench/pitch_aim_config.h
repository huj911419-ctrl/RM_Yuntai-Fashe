#ifndef PITCH_AIM_CONFIG_H
#define PITCH_AIM_CONFIG_H

/* 摩擦轮台架临时 Pitch 枪管俯仰配置（CAN2 DM4310 直驱，右摇杆上下 CH1 / USB 租约控制）。
 * 2026-12-03 实测电机寄存器与行程：PMAX=3.14 rad (0x15)、VMAX=30 rad/s (0x16)、
 * TMAX=10 Nm (0x17)；水平零点 0.326 rad；自然下垂最低 -0.662 rad，上限 +0.784 rad；
 * 水平稳态重力平衡力矩实测约 1.18 Nm。 */
#ifndef PITCH_AIM_ENABLE_OUTPUT
#define PITCH_AIM_ENABLE_OUTPUT 1
#endif
#if PITCH_AIM_ENABLE_OUTPUT != 0 && PITCH_AIM_ENABLE_OUTPUT != 1
#error "PITCH_AIM_ENABLE_OUTPUT must be 0 or 1"
#endif

/* 达妙 DM4310 协议参数：CAN2 上 ESC_ID=0x04（发送），MASTER_ID=0x54（反馈），
 * 与同总线的拨弹盘（0x00 / 0x10）共用 CAN2。 */
#define PITCH_AIM_ESC_ID                 0x04U
#define PITCH_AIM_MASTER_ID              0x54U
#define PITCH_AIM_MIT_PMAX_RAD           3.14f
#define PITCH_AIM_MIT_VMAX_RAD_S         30.0f
#define PITCH_AIM_MIT_TMAX_NM            10.0f
#define PITCH_AIM_DIRECTION              1
#define PITCH_AIM_TRANSMISSION           1.0f
#define PITCH_AIM_ZERO_MOTOR_RAD         0.326f
#define PITCH_AIM_WRAP_MOTOR_RAD         6.28f
#define PITCH_AIM_TORQUE_LIMIT_NM        4.0f
#define PITCH_AIM_TEMPERATURE_C          60.0f
#define PITCH_AIM_FEEDBACK_TIMEOUT_MS    100U
#define PITCH_AIM_SETUP_TIMEOUT_MS       3000U
#define PITCH_AIM_RETRY_MS               10U

/* 机械行程硬限位（rad，相对设零后的水平位置），软边际 0.05 -> 软区间 [-0.80, +0.78] rad。 */
#define PITCH_AIM_MIN_RAD                -0.85f
#define PITCH_AIM_MAX_RAD                0.83f
#define PITCH_AIM_SOFT_MARGIN_RAD        0.05f

/* 实测调参 LQR+ESO 参数与重力补偿（可用 USB `pitch gain` 在停机态微调）。 */
#define PITCH_AIM_INERTIA_KG_M2          0.02f
#define PITCH_AIM_DAMPING_NM_S_RAD       0.02f
#define PITCH_AIM_COULOMB_NM             0.0f
#define PITCH_AIM_COULOMB_VELOCITY_RAD_S 0.04f
#define PITCH_AIM_K_POSITION             18.0f
#define PITCH_AIM_K_VELOCITY             0.70f
#define PITCH_AIM_K_INTEGRAL             2.5f
#define PITCH_AIM_INTEGRAL_LIMIT_NM      1.5f
#define PITCH_AIM_ANTIWINDUP_RATE_S      2.0f
#define PITCH_AIM_ESO_BANDWIDTH_RAD_S    20.0f
#define PITCH_AIM_ESO_GAIN               0.0f
#define PITCH_AIM_DISTURBANCE_LIMIT_NM   2.0f
#define PITCH_AIM_COMPENSATION_LIMIT_NM  1.0f
#define PITCH_AIM_COMPENSATION_SLEW_NM_S 3.0f
#define PITCH_AIM_TORQUE_SLEW_NM_S       80.0f
#define PITCH_AIM_GRAVITY_COS_NM         1.18f
#define PITCH_AIM_GRAVITY_SIN_NM         0.0f

/* DT7 右摇杆上下（DBUS CH1 = channel[1]）速度控制、解锁与 USB 测试租约配置。 */
#define PITCH_AIM_STICK_CHANNEL          1U
#define PITCH_AIM_STICK_DIRECTION        1
#define PITCH_AIM_STICK_DEADBAND         (80.0f / 660.0f)
#define PITCH_AIM_STICK_EXPO             0.5f
#define PITCH_AIM_MAX_RATE_RAD_S         1.0f
#define PITCH_AIM_ACCEL_RAD_S2           3.0f
#define PITCH_AIM_DECEL_RAD_S2           5.0f
#define PITCH_AIM_TRACKING_WINDOW_RAD    0.25f
#define PITCH_AIM_MAX_TRACKING_ERROR_RAD 0.5f
#define PITCH_AIM_MAX_MEASURED_RATE_RAD_S 6.0f
#define PITCH_AIM_ARM_DWELL_MS           300U
#define PITCH_AIM_MAX_STEP_MS            10U
#define PITCH_AIM_USB_LEASE_MS           500U

/* USB `pitch gain` 停机态在线调参边界。 */
#define PITCH_AIM_GAIN_KP_MAX            50.0f
#define PITCH_AIM_GAIN_KV_MAX            10.0f
#define PITCH_AIM_GAIN_KI_MAX            20.0f
#define PITCH_AIM_GAIN_GRAVITY_MAX       4.0f

#endif
