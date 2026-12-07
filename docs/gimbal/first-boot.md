# 云台实物上板首启清单（传感器与只读 USB）

这张清单用于运行默认配置（`GIMBAL_ENABLE_MOTOR_OUTPUT=0`）的 DM-MC02。只用板子和 USB 即可完成。以下是实板验收条件，尚无实板读数。

| 顺序 | 操作 | 在实板回包中核对 |
| --- | --- | --- |
| 1 | 在 USB CDC 终端输入 `version`，再输入 `status raw`。 | 保存 `[firmware]` 的 profile 和 build。固件标识为 `gimbal_dual`。状态报告应以 `complete=1` 结束。 |
| 2 | 静置板子，间隔片刻两次查询 `imu`。 | `sensor_stage=READY`、`sensor_fault=0x0`，且 `samples` 增加。默认静止校准需要 1000 个样本。完成后应看到 `[attitude]` 的 `stage=1` 和 `[angles]` 的 `valid=1`。角度单位为 mrad。|
| 3 | 输入 `lqr` 检查芯片上的固定样本自测。 | 预期为 `result=PASS samples=12 yaw_matched=12 pitch_matched=12 first_mismatch=0`。每帧核对状态、计算力矩和 ESO 补偿力矩，力矩容差为 5 µN·m。参考源码和两份仿真参数随仓库提供。|
| 4 | 轻轻晃动板子，运动期间查询 `lqr imu`。 | 应看到 `source=BMI088 frame=board result=COMPLETE samples=32` 和两个轴的 `status=ok`。连续查询时 `last_ms` 应更新。默认每 2 ms 一帧，32 帧覆盖约 62 ms。两个峰值字段都以 mN·m 表示模型结果。|
| 5 | 查询 `events`、`record`，保存同一上电会话的输出。 | `events` 给出状态变化与时间戳。`record` 给出可读取的序号区间。若 `first < next`，用 `record <first 的实际数值>` 读取最多四条任务快照。遇到 `record_missing` 时应在日志标记缺失。|

在 `status`、`status raw` 和周期状态报告中找到 `[imu_telem]`。`valid=1` 时，`sample_ms` 是传感器采样时刻，`ref` 标识姿态参考系。角度单位为 mrad，`gyro_xyz_mrad_s` 是板坐标 X、Y、Z 三轴去零偏后的角速度，单位为 mrad/s。连续航向失效时 `yaw_mrad=NA`。整帧无效时，遥测行给出阶段和故障位。

若 `lqr imu` 返回 `WAITING`，先查 `imu` 的校准进度。若返回 `STALE`、`INVALID` 或 `MODEL_REJECTED`，保存原回包及 `imu`、`events` 的同次上电记录。六轴 BMI088 的 Yaw 是相对姿态，长期会漂移。此次检查只验证板坐标下的采样与计算。

本次指定的 Pitch 电机为达妙 DM4310，Yaw 型号待确认。此前提供的 CAN ID 属于拨盘。云台配置定义见 [双轴配置头](../../application/gimbal_dual/gimbal_dual_config.h) 和 [硬件配置实现](../../application/gimbal_dual/hardware_config.c)，板载姿态配置见 [IMU 配置头](../../application/gimbal_dual/gimbal_imu_config.h)。验收时将板卡标识、固件版本和上述原始回包一同保存在本地。

## Pitch 单轴联调

在 `application/bench_features.h` 选择 `BENCH_ENABLE_PITCH=1`、`BENCH_ENABLE_YAW=0`。在 `gimbal_dual_config.h` 填写 Pitch 的 ESC ID、反馈 MASTER ID、相对编码器零位的机械上下限，核对传动比、方向与扭矩限值。在 `gimbal_imu_config.h` 核对 BMI088 轴映射。默认输出开关为 `0`。确认这些配置后，将 `GIMBAL_ENABLE_MOTOR_OUTPUT` 设为 `1` 并重新构建。DT7 选择 Pitch 或双轴，摇杆回中并切 OFF，待驱动完成 MIT 模式握手、IMU 完成静止校准后，再切手动。停用 Yaw 时固件只向 Pitch 发送 CAN 帧。

恢复双轴前还需填写 Yaw 的电机协议量程、ID 和机械行程。USB 参数组 `gimbal_lqr` 按 Yaw、Pitch 顺序分别提供 `k_position`、`k_velocity`、`k_integral`。

## 可选上位机角度跟踪

默认 `BENCH_ENABLE_HOST_TRACK=0`。用 `make -f Makefile.gimbal -j BENCH_ENABLE_HOST_TRACK=1` 构建跟踪版。板上使用 USART10，115200 baud、8N1。上位机串口 TX 接 MCU 的 PE2（RX），两端共地。需要改用其他串口时，在 `DualPortInit()` 之前将已初始化且已配置接收中断的 8N1 UART 句柄交给 `DualPortBindHostTrackUart()`。UART5 专供 DT7。

姿态有效后，将 DT7 摇杆回中并把 S2 拨到下位 OFF，在当前 IMU 参考系下开始连续发送目标。用 USB 的 `host_track` 查询确认收到新帧，再将 S2 拨到中位跟踪。S1 仍选择轴，S2 上位仍为手动。跟踪时目标超过 100 ms 没有更新、收到 CRC 错帧或参考系改变，控制器停机。恢复有效输入后，回中切到 OFF，再选择跟踪。

每帧 17 字节，多字节字段均按小端序发送。

| 字节偏移 | 字段 | 编码 |
|---|---|---|
| 0–1 | 帧头 | 固定 `48 54`（十六进制） |
| 2 | 序号 | uint8，每帧加一，255 后回到 0 |
| 3–6 | `yaw_rad` | IEEE 754 binary32，相对当前 IMU 零点的航向角；跨 ±π 走最短路径 |
| 7–10 | `pitch_rad` | IEEE 754 binary32，俯仰角，rad |
| 11–14 | `yaw_rate_rad_s` | IEEE 754 binary32，航向速度前馈，rad/s；固定姿态填 0 |
| 15–16 | CRC16 | CRC-16/MCRF4XX，覆盖字节 0–14，初值 0xFFFF，右移多项式 0x8408，最终异或 0 |

序号按模 256 前进 1–127 时接受更新。重复、倒序和恰好相差 128 的帧均不续期。有效期从最后一个字节的板端中断接收时间起算。可用于核对发送端的样帧为 `48 54 FD 00 00 A0 3F 00 00 00 BF 00 00 00 3E 02 67`，对应序号 253、Yaw 1.25 rad、Pitch −0.5 rad、Yaw 速度 0.125 rad/s。
