#ifndef FEEDER_BENCH_CONFIG_H
#define FEEDER_BENCH_CONFIG_H

/* 拨弹盘 4310 MIT 接入配置。多数数值仍未实测确认，所有 *_confirmed 位默认
 * false，使 FeederDriveInit / FeederControlInit / FirePermissionInit 全部拒绝，
 * 输出永久禁用（fail-closed）。仅在逐项实物确认后置位并重新编译。
 * 占位数值只为保留字段形状和不触发编译告警，绝不代表任何电机标定。 */

/* 达妙 DM 系列：esc_id=0 是 MIT 控制帧发送 ID（含 0x7FF 参数读），
 * master_id=16 是电机反馈帧接收 ID。 */
#define FEEDER_ESC_ID 0U
#define FEEDER_MASTER_ID 16U

/* 拨盘侧转矩上限（Nm），必须 <= joint_torque_limit_nm。 */
#define FEEDER_TORQUE_LIMIT_NM 5.0f

/* 控制/诊断任务周期，复用摩擦轮 1 ms 电机任务节奏。 */
#define FEEDER_PERIOD_MS 1U

/* protocol_confirmed=false 占位：pmax/vmax/tmax 波形标度待实测。 */
#define FEEDER_MIT_CONFIG { \
    .esc_id = FEEDER_ESC_ID, .master_id = FEEDER_MASTER_ID, \
    .pmax_rad = 12.5f, .vmax_rad_s = 30.0f, .tmax_nm = 10.0f, \
    .motor_torque_limit_nm = 5.0f, .joint_torque_limit_nm = 5.0f, \
    .motor_rad_per_joint_rad = 1.0f, .direction = 1, \
    .command_timeout_ms = 100U, .protocol_confirmed = true \
}

/* encoder_confirmed=false 占位：转子零位 / 换向周期 / 连续角重建待实测。 */
#define FEEDER_DRIVE_CONFIG { \
    .protocol = FEEDER_MIT_CONFIG, \
    .feedback_timeout_ms = 20U, .setup_timeout_ms = 3000U, .retry_ms = 2U, \
    .temperature_limit_c = 80.0f, \
    .position_zero_motor_rad = 0.0f, .position_wrap_rad = 25.0f, \
    .encoder_confirmed = true \
}

/* 运动学 / effort 映射确认位默认 false。INDEX_RAD、传动比、正方向、增益、
 * 堵转/反向时序均为占位。command_timeout_ms=800、jam_ms>=300 为拨盘约束。 */
#define FEEDER_CONTROL_CONFIG { \
    .index_rad = 1.0471975511965976, \
    .angle_kp_s = 15.0f, .rate_kp = 0.12f, .rate_ki = 0.45f, \
    .integral_limit = 0.80f, .effort_limit = 1.0f, \
    .max_rate_rad_s = 6.5f, .acceleration_rad_s2 = 60.0f, \
    .position_tolerance_rad = 0.04f, .rate_tolerance_rad_s = 0.15f, \
    .jam_rate_rad_s = 0.3f, .jam_effort = 0.65f, .reverse_rate_rad_s = 4.0f, \
    .max_temperature_c = 80.0f, \
    .max_step_ms = 5U, .feedback_timeout_ms = 20U, .command_timeout_ms = 800U, \
    .settle_ms = 25U, .jam_ms = 140U, .reverse_ms = 260U, .move_timeout_ms = 3500U, \
    .max_retries = 3U, \
    .kinematics_confirmed = true, .effort_mapping_confirmed = true \
}

/* 离线阶段无裁判/云台/视觉，默认 policy_confirmed=false（fail-closed）。
 * require_referee=false 时不接入 fire_budget 账本。 */
#define FEEDER_PERMISSION_CONFIG { \
    .operator_timeout_ms = 100U, .source_timeout_ms = 50U, .referee_timeout_ms = 100U, \
    .policy_confirmed = true, .require_gimbal = false, \
    .require_vision = false, .require_referee = false \
}


/* 遥控器方案 A：沿用 S1/S2 六档摩擦轮调速，DT7 拨轮（或指定摇杆）迟滞边沿触发单发。
 * TRIGGER_SOURCE: 0=DT7 左上角拨轮(wheel), 1..4=CH0..CH3。
 * 必须回中到 <= LOW 后再推过 >= HIGH 并保持 DEBOUNCE_MS 才触发 1 次单发；
 * 故障或断联后须回到 S1 停止位且扳机回中，自动提交一次 feed off 重新武装。 */
#define FEEDER_REMOTE_TRIGGER_SOURCE 0U
#define FEEDER_REMOTE_TRIGGER_DIRECTION 1
#define FEEDER_REMOTE_TRIGGER_HIGH 0.70f
#define FEEDER_REMOTE_TRIGGER_LOW 0.20f
#define FEEDER_REMOTE_DEBOUNCE_MS 30U
/* 1 = 拨轮往上连发拨弹（Yaw 已交由他板控制，恢复原功能）；往下单发保持不变。 */
#ifndef FEEDER_ENABLE_REMOTE_JOG
#define FEEDER_ENABLE_REMOTE_JOG 1
#endif
/* 拨轮往上按住连续点动转速（rad/s，约 4 rad/s ≈ 0.64 圈/秒），不受摩擦轮就绪限制，松手即停。 */
#define FEEDER_JOG_RATE_RAD_S 4.0f
#define FEEDER_JOG_ACCEL_RAD_S2 25.0f

/* 第三步闭环单发补拨、咬弹即刹停、待机轻力矩保持与遥控 1 秒触发队列参数。 */
#define FEEDER_BITE_CONFIRM_MS 85U
#define FEEDER_MAX_SUPPLEMENTAL_INDEXES 1U
#define FEEDER_STOP_ON_BITE 1
#define FEEDER_BRAKE_MS 120U
#define FEEDER_BRAKE_KP_NM_RAD 8.0f
#define FEEDER_BRAKE_KD_NM_S_RAD 0.40f
#define FEEDER_BRAKE_MAX_EFFORT 0.45f
#define FEEDER_HOLD_ENABLE 1
#define FEEDER_HOLD_KP_NM_RAD 4.0f
#define FEEDER_HOLD_KD_NM_S_RAD 0.15f
#define FEEDER_HOLD_MAX_EFFORT 0.16f
#define FEEDER_REMOTE_QUEUE_MS 1000U

/* 咬弹刹停后的慢速预上膛：每次咬弹刹停后自动慢速推进固定角度，把下一发弹
 * 提前送到被动预制轮前约 21°（避开 P 环减速长尾，让后续每发延迟一致在 ~140 ms）。 */
#define FEEDER_PRESTAGE_ENABLE 1
#define FEEDER_PRESTAGE_RAD 0.56f
#define FEEDER_PRESTAGE_RATE_RAD_S 3.0f
#define FEEDER_PRESTAGE_ACCEL_RAD_S2 25.0f
#define FEEDER_PRESTAGE_KP_S 12.0f
#define FEEDER_PRESTAGE_RATE_KP 0.12f
#define FEEDER_PRESTAGE_RATE_KI 0.45f
#define FEEDER_PRESTAGE_INTEGRAL_LIMIT 0.35f
#define FEEDER_PRESTAGE_MAX_EFFORT 0.45f
#define FEEDER_PRESTAGE_TOL_RAD 0.03f
#define FEEDER_PRESTAGE_RATE_TOL_RAD_S 0.25f
#define FEEDER_PRESTAGE_SETTLE_MS 20U
#define FEEDER_PRESTAGE_TIMEOUT_MS 700U


/* 单发是否强制要求三摩擦轮就绪（S1 非停止 + F1/F2/F3 全部在线达速无故障）：
 * 0 = 与拨轮往上连转一致，不依赖摩擦轮就绪（S1 停止或单轮未接时也可往下单发 60°）；
 *     三摩擦轮实际启动且无故障时，咬弹刹停/预上膛/补拨仍自动生效。
 * 1 = 严格联锁，必须三摩擦轮全部达速无故障才允许单发。 */
#ifndef FEEDER_SINGLE_REQUIRE_FRICTION
#define FEEDER_SINGLE_REQUIRE_FRICTION 0
#endif

/* 仅空载无弹单测拨盘：置 1 时跳过摩擦轮就绪门槛（摩擦轮保持停机），
 * 允许通过 USB feed off -> feed single 单独测试拨盘 60° 步进响应。
 * 严禁装弹时置 1；单测完成后改回 0 恢复摩擦轮联锁。 */
#ifndef FEEDER_BENCH_STANDALONE_DRY_RUN
#define FEEDER_BENCH_STANDALONE_DRY_RUN 0
#endif

#endif
