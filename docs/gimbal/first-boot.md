# 云台实物上板首启清单（传感器与只读 USB）

这张清单用于已运行云台观察固件的 DM-MC02。只用板子和 USB 即可完成。以下是实板验收条件，尚无实板读数。

| 顺序 | 操作 | 在实板回包中核对 |
| --- | --- | --- |
| 1 | 在 USB CDC 终端输入 `version`，再输入 `status raw`。 | 保存 `[firmware]` 的 profile 和 build。当前观察版标识为 `gimbal_observe`。状态报告应以 `complete=1` 结束。 |
| 2 | 静置板子，间隔片刻两次查询 `imu`。 | `sensor_stage=READY`、`sensor_fault=0x0`，且 `samples` 增加。默认静止校准需要 1000 个样本。完成后应看到 `[attitude]` 的 `stage=1` 和 `[angles]` 的 `valid=1`。角度单位为 mrad。|
| 3 | 输入 `lqr` 检查芯片上的固定样本自测。 | 预期为 `result=PASS samples=12 yaw_matched=12 pitch_matched=12 first_mismatch=0`。每帧核对状态、计算力矩和 ESO 补偿力矩，力矩容差为 5 µN·m。参考源码和两份仿真参数随仓库提供。|
| 4 | 轻轻晃动板子，运动期间查询 `lqr imu`。 | 应看到 `source=BMI088 frame=board result=COMPLETE samples=32` 和两个轴的 `status=ok`。连续查询时 `last_ms` 应更新。默认每 2 ms 一帧，32 帧覆盖约 62 ms。两个峰值字段都以 mN·m 表示模型结果。|
| 5 | 查询 `events`、`record`，保存同一上电会话的输出。 | `events` 给出状态变化与时间戳。`record` 给出可读取的序号区间。若 `first < next`，用 `record <first 的实际数值>` 读取最多四条任务快照。遇到 `record_missing` 时应在日志标记缺失。|

在 `status`、`status raw` 和周期状态报告中找到 `[imu_telem]`。`valid=1` 时，`sample_ms` 是传感器采样时刻，`ref` 标识姿态参考系。角度单位为 mrad，`gyro_xyz_mrad_s` 是板坐标 X、Y、Z 三轴去零偏后的角速度，单位为 mrad/s。连续航向失效时 `yaw_mrad=NA`。整帧无效时，遥测行给出阶段和故障位。

若 `lqr imu` 返回 `WAITING`，先查 `imu` 的校准进度。若返回 `STALE`、`INVALID` 或 `MODEL_REJECTED`，保存原回包及 `imu`、`events` 的同次上电记录。六轴 BMI088 的 Yaw 是相对姿态，长期会漂移。此次检查只验证板坐标下的采样与计算。

本次指定的 Pitch 电机为达妙 DM4310，Yaw 型号待确认。此前提供的 CAN ID 属于拨盘。云台配置定义见 [双轴配置头](../../application/gimbal_dual/gimbal_dual_config.h) 和 [硬件配置实现](../../application/gimbal_dual/hardware_config.c)，板载姿态配置见 [IMU 配置头](../../application/gimbal_dual/gimbal_imu_config.h)。验收时将板卡标识、固件版本和上述原始回包一同保存在本地。
