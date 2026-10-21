# 遥控器与视觉输入层

本目录只负责**输入协议解析和标准化请求**，不直接写电机 CAN。

- `dual_remote.c/h`：DT7 DBUS 遥控通道、S1/S2 挡位、回中 OFF 解锁、死区/灵敏度曲线；输出两轴的目标角速度和有效期。
- `gimbal_vision.c/h`：解析 `vision_protocol_26` 的 CRC、序号、Yaw/Pitch 目标角和可选可信 Yaw 速度；检查时效、单位与参考会话。
- `friction_remote.c/h`：三摩擦轮遥控输入，不与云台控制冲突。

真正负责仲裁命令、检查 IMU/电机和输出限制的是 `application/gimbal_dual/dual_runtime.c` 和 `application/gimbal_control/dual_gimbal.c`。

```text
DBUS/视觉输入 → robot_cmd → DualRuntimeStep → DualGimbalStep → 轨迹/P-PI/补偿 → MIT → CAN
```

每份输入保留原始接收时间；读快照不能刷新旧输入有效期。通信失效或切换模式时必须经过明确的停机/重新授权规则。详情见 `docs/gimbal/README.md`。
