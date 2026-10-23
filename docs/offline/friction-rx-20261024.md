# 摩擦轮 CAN 反馈诊断验证 · 2026-10-24

本阶段软件开发完成，离线验证及 ARM 构建通过；实物与比赛性能仍未验证。没有连接串口/ST-Link、烧录或向实机发送指令，没有修改待确认硬件参数。云台与摩擦轮继续独立。

## 实现及范围

正式路径为 DJI 接收回调 → 原子反馈快照 → DjiSpeedGroupRead → FrictionTask → FrictionRecorderPush → USB scope schema=2 → PC 解析/CSV/指标。速度/电流原有平滑与 PID 保持；异常长度或编码器越界反馈改为拒收，不刷新在线时间。接受/拒收计数模 2^32 回绕，原有 DWT feed_cnt 仍仅用于时间差。

每条任务记录增加最近有效原始 RPM/电流、编码器、方向与两个累计数。不会保存全部中间帧，不把回调数当总线到达率或丢帧数。scope 仍只读/诊断冻结，无控制续租、清故障或使能功能。新工具兼容 schema=1；缺失原始数据留空，不伪造为 0。使用见 [scope 说明](../friction-scope.md)。

## 实际执行结果

- 完整独立主机构建/CTest：122/122 通过，含控制、协议、双轴/虚拟硬件、异常、边界及构建检查。
- 新增真实驱动回调测试：65,536 种有符号 RPM/电流组合、255 种非法长度、57,344 种非法编码器（合计 57,599 拒收帧）通过；保留有效帧的平滑公式。
- 同毫秒多帧、接受/拒收 uint32 回绕、非法帧不续在线、超时锁存、恢复后需新的 OFF、单轮 F1/F2/F3 固定编号映射通过。
- 11 个 Python 测试方法通过：实际 C 任务与格式器产物、假串口、旧格式兼容、缺行/重复/越界/计数倒退/伪造变化拒绝，以及 CSV/文件输出。
- 6/6 ASan+UBSan 检查通过：friction_recorder、friction_rx_feedback、friction_scope_fault、friction_scope_manual、friction_usb_log、friction_scope_tools。
- 9/9 ARM 构建及符号/调用链隔离检查通过。观察版 CAN TX 仍不存在；拨弹、发射许可与测速模块仍未链接进正式固件。USB 关闭版没有记录缓冲。

## 同毫秒反馈夹具数据

由真实生产回调、任务和 USB 格式器生成 3 条任务记录，跨度 2 ms、最大任务记录间隔 1 ms。三轮均先收到 1 帧，随后同毫秒增加 4 帧，最后没有新反馈。F1 还注入 1 帧非法长度。注入值为纯软件测试数据，不是电机测量或动态模型。

| 指标 | F1 | F2 | F3 |
| --- | ---: | ---: | ---: |
| 窗口内反馈时间戳变化次数（含首条） | 1 | 1 | 1 |
| 首尾接受计数差 | 4 | 4 | 4 |
| 拒收计数差 | 1 | 0 | 0 |
| 未单独保存的中间帧 | 3 | 3 | 3 |
| 保留的新原始值快照（含首条） | 2 | 2 | 2 |
| 原始与滤波逻辑转速差 RMSE / RPM | 106.066031 | 106.066031 | 106.066031 |

初始物理 RPM 分别 +1000 / -1000 / +1000；按各轮方向换算逻辑后均为 +1000。已有速度滤波的前两条任务结果为 850.000 / 999.924 RPM。106.066031 是原始/滤波差的算术结果，**不是跟踪误差或性能指标**。此导出夹具始终失能，跟踪 RMSE、峰值跟踪误差和触限比例正确返回 null；响应/稳定时间也不作推断。实际故障重授权回归另外在主机模拟发送器中验证，不操作真实电机。

## 资源与 ARM 产物

记录器 52,280 B，比前版增加 12,288 B；摩擦轮总 BSS 增加 12,376 B（另有任务原始反馈缓存/对齐）。单个 DJI 实例还增加 12 B 接收元数据，随既有注册分配；不新增 IRQ 堆分配。关闭 USB 后不分配记录器和任务记录缓存，驱动的故障过滤/计数仍存在。

静态栈：MotorTask 16 B → FrictionTask 200 B → PublishTelemetry 552 B → FrictionRecorderPush 232 B，四帧合计 1,000 B。DecodeDJIMotor 16 B，DJIMotorGetFeedback 16 B，USB 格式函数 360 B。此加和不含完整库调用链、异常/FPU 上下文，也不是动态高水位。控制任务配置为 512 words，实物仍须检查裕量与执行耗时。

| ARM 配置 | text / B | data / B | bss / B |
| --- | ---: | ---: | ---: |
| gimbal_observe | 116516 | 352 | 79336 |
| gimbal_controlled | 117060 | 352 | 79336 |
| friction_bench | 137364 | 1512 | 104400 |
| observe_all_off | 79308 | 100 | 40384 |
| observe_remote_only | 106148 | 352 | 78952 |
| observe_raw_imu | 116540 | 352 | 79336 |
| observe_vision_off | 116428 | 352 | 79336 |
| controlled_pitch_off | 117100 | 352 | 79336 |
| friction_usb_off | 74756 | 888 | 33952 |

三个正式产物在 build/{friction_bench,gimbal_observe,gimbal_controlled}/ 下，各含对应 Meta-Embedded-NG-应用名.elf/.hex/.bin；其哈希保存在同名 [JSON 报告](friction-rx-20261024.json)。镜像编译成功不等于可直接驱动硬件。

## 复现命令

在仓库根目录执行；全是本机测试、文件分析和编译。metrics.json/CSV 要使用新路径，工具拒绝覆盖已有证据。

```bash
cmake -S tests -B build/host-tests
cmake --build build/host-tests -j8
ctest --test-dir build/host-tests --output-on-failure
python3 tests/verify_offline.py --jobs 8 --output build/friction-rx-rerun/host
python3 tools/gimbal/verify_firmware.py --jobs 8 --output build/friction-rx-rerun/arm
mkdir -p build/friction-rx-rerun/evidence
build/host-tests/friction_configured --rx-sample build/friction-rx-rerun/evidence/scope.txt
python3 tools/friction/scope.py build/friction-rx-rerun/evidence/scope.txt --output build/friction-rx-rerun/evidence/metrics.json --csv build/friction-rx-rerun/evidence/samples.csv
python3 tests/friction_recorder/test_scope.py build/host-tests/friction_usb_log build/host-tests/friction_configured
make ROBOT=friction_bench BUILD_DIR=build/friction-rx-rerun/stack OPT='-Og -fstack-usage' -j8
cmake -S tests -B build/friction-rx-rerun/sanitized -DCMAKE_C_FLAGS='-fsanitize=address,undefined -fno-omit-frame-pointer -fno-pie' -DCMAKE_EXE_LINKER_FLAGS='-fsanitize=address,undefined -no-pie'
cmake --build build/friction-rx-rerun/sanitized --target friction_recorder friction_configured friction_usb_log -j8
ctest --test-dir build/friction-rx-rerun/sanitized --output-on-failure -R '^(friction_recorder|friction_rx_feedback|friction_scope_fault|friction_scope_manual|friction_usb_log|friction_scope_tools)$'
```

完整本地测试报告：`build/friction-rx-20261024/host-verified/20261023T165847Z-92dcd25e/report.json`。源代码指纹：`475102ad724d02642ca89022d3993a04c41c9e609db75c697b33c0ab7792b8d6`，311 个文件。Python 工具、合成原始日志及编译产物另有 SHA-256，见 JSON。

仍待开发/实测：独立 IRQ 全速逐帧缓冲与经确认的亚毫秒时钟、自动实机试验执行器、实测模型拟合、裁判预算所有权、真实拨弹及光电捕获 BSP。实机参数/接线/机械限位、CAN 到达率、USB 吞吐、控制及 IRQ 耗时、实际比赛操作和跟踪性能均未验收。
