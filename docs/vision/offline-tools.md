# 视觉协议离线工具

`tools/vision/vision_tool.py` 生成/检查/回放现有 34 字节视觉输入，不打开串口或网络，不更改生产协议。固定、匀速、正弦和突然反向目标可设置频率、接收延迟、定期丢帧、CRC 破坏和目标丢失区间。序号按源帧递增，丢帧仍消耗序号。

```bash
cmake -S tests -B build/host-tests
cmake --build build/host-tests -j8
python3 tools/vision/vision_tool.py generate build/vision-sine.jsonl --scenario sine --frequency 0.5
python3 tools/vision/vision_tool.py inspect build/vision-sine.jsonl
python3 tools/vision/vision_tool.py replay build/vision-sine.jsonl --output build/vision-sine-report.json
ctest --test-dir build/host-tests -R vision_offline_tool --output-on-failure
```

输出文件必须尚不存在；重跑选择新文件名。生成单位固定 rad、rad/s；参考为虚拟 IMU 的相对惯性坐标。`source_ms` 是文件元数据，不会进入旧协议；真实包没有曝光时间戳、Pitch 速度或加速度，不能据此声称完成延迟补偿。can_shoot 始终生成 0，目标跟踪不触发发射。

回放器 `vision_replay` 只在主机构建，执行真实 `VisionUnpackRxFrameWithSequence → GimbalVisionReceiveByte → DualRuntimeStep → DualGimbalStep → DmMitEncodeTorque → VirtualSend → 虚拟电机/CAN反馈/BMI088`。Python 编码与 C 解析逐字段交叉验证，含负数、序号255、逐字节破坏；控制算法和故障状态机不另写一份。

虚拟遥控在 0–3 s 保持 OFF，之后选择 AUTO，双轴硬件/安装参数来自已有 **假设** VirtualRuntimeConfig 和 VirtualPlantConfig，不会复制到 firmware。每 1 ms 推进模型、每 2 ms 控制，3500 ms 后且双轴运行、无故障、有有效目标才计指标。输入至少持续 3500 ms；收到最后一包时结束，未额外模拟结束后的断流（断流另有虚拟硬件故障测试）。

报告含总帧/协议有效帧/目标管理更新数、实际 MIT 力矩帧数、双轴运行证据、故障时间和恢复后是否自启，以及每轴 RMSE、峰值误差和饱和比例。这里误差参考**最近接收的视觉目标**，不是曝光时刻或当前真实目标；延迟用例不能解释为完整端到端瞄准精度。故障后样本数量减少会明确报告，不用停机后的零输出稀释误差。接收失败后包恢复仍保持停机，必须显式 OFF 建新会话。

视觉端的相机、标定、识别、坐标变换、实际通信绑定及比赛跟踪性能仍待验证。
