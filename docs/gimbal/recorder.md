# 云台记录器与配置检查

这是云台专用记录通道；摩擦轮仍用自己的 USB 工具。正式 GimbalTask 在 DualRuntimeStep 后采集同一控制步的轨迹、惯性角/角速度、请求力矩、积分、饱和标记、模式、参考 ID、故障及运行掩码。控制/IRQ 不打印文本；USB 任务每次在短临界区复制一个样本后格式化。

## 内存与采样

固定 256 样本、正常间隔 10 ms（100 Hz，约 2.56 s 历史），环形缓冲覆盖时累计 overwritten。首次出现无故障、有效姿态和遥控输入后才允许自动故障冻结；启动未就绪期间仍持续记录，不提前消耗故障窗口。此后运行故障的新位立即采集，即使不足 10 ms；再保留 16 个采样点后冻结，直到重启。预期的未标定 CONFIG 位不触发冻结。没有 USB 清除/重装/授权命令。序号溢出冻结，不重用旧序号。复位丢失 RAM 历史，尚无掉电存储。

这是一条**降采样记录**，不能用它证明 2 ms 控制任务完全没有抖动；须配合 `timing` 查询。`torque` 是控制器请求的关节 Nm，不是测得的电机实际转矩；`running` 是该步驱动状态，不是永久授权。正常记录器占用约 20 KiB，见 ARM map/size；BENCH_ENABLE_USB=0 时缓冲和采集代码一起裁掉，空查询不产生数据。

## 只读导出

- `record`：schema、当前序号窗口、覆盖数、触发位置、冻结状态与 armed（自动触发已就绪）。
- `record 123`：从序号 123 开始，最多 4 个样本。无此序号明确返回 missing；队列未排空返回 BUSY。
- `[rec]` 是样本头；每个样本必须有两行 `[rec_axis]`。轴字段为 SI 值乘 1000000 的整数，分别是 rad、rad/s、Nm；flags 位 1=姿态可用且新鲜，2=数值有限，4=定点导出范围足够。
- 所有值只描述本次开机的同一参考会话。输出结尾 complete=0、缺行、重复序号、反序时间、跨重启日志不能算完整测量。

未来有硬件时，明确选设备后才能执行（本轮未连接串口）：

```bash
python3 tools/gimbal/capture_records.py --port /dev/serial/by-id/实际设备 --seconds 30 --output logs/gimbal/live-001
python3 tools/gimbal/capture_records.py --port /dev/serial/by-id/实际设备 --output logs/gimbal/fault-001
python3 tools/gimbal/recording.py logs/gimbal/live-001/records.txt --output logs/gimbal/live-001/analysis.json
```

第一条连续读取新样本，追上数据后每隔至少 5 ms 再询问，避免空轮询挤占 USB；USB 速度不足导致覆盖会明确失败，不能补造样本。第二条要求已冻结，导出故障窗口；工具检查固件身份，不会向摩擦轮发云台查询。目录必须新建，不覆盖旧证据。断线停止，不重连重放。工具仅停用周期显示，结束后可 `stream on` 恢复显示，不更改控制权限。

分析仅对 flags=7、无故障且对应驱动 running 的样本计算 RMSE/峰值误差/饱和比例，另报无效样本、故障、时间间隔、丢样和参考变化；无有效样本返回 null，不能把观察版的零输出解释为性能优良。阶跃响应需要明确实验起始时间（相对第一样本 ms）和起止角度 rad：

```bash
python3 tools/gimbal/recording.py logs/gimbal/live-001/records.txt --axis 0 --step-start-ms 100 --step-from 0 --step-to 0.1
```

阶跃窗口要求连续有效、同一参考、无丢帧；报告首次 90% 响应、10–90% 上升、超过终值的超调和 ±2% 带内持续至少 200 ms 的稳定时间。未达到则 null。用户须确保外部命令实际是所指定阶跃；不能把移动目标代入。

## 硬件记录检查

```bash
python3 tools/gimbal/check_profile.py docs/gimbal/hardware-profile.json --allow-incomplete
python3 tools/gimbal/check_profile.py docs/gimbal/hardware-profile.json
```

前者允许未知项以便离线 CI；后者当前应退出 2 并列出缺失项。校验单位、数值、左右手坐标、ID 冲突、限位/安全区、传动/力矩预算、协议量化、UART 所有权和视觉协议缺失字段。不会自动填空、写 C 配置或允许硬件输出。完整记录也仅代表文本一致，实际固件的 Init 和实物核验仍是独立门槛。完整记录标准包含惯量/摩擦等测量项；当前算法禁用某些前馈时不一定需要所有项才能单项调试。

测试：`ctest --test-dir build/host-tests -R 'recorder|record_checker|dual_task|dual_usb' --output-on-failure`。
