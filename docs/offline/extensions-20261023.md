# 2026-10-23 离线扩展与优化交付

本轮约定的六项离线软件已实现，当前代码提交 `a3a55ce69106e0f036ccd65adb1fef21460faa58`。完整机器证据见 [extensions-20261023.json](extensions-20261023.json)。云台和摩擦轮继续独立；没有烧录、打开串口/调试器、发送实机电机帧或修改未确认的硬件参数。拨弹与许可模块只做主机验证及独立 ARM 对象编译，三个正式固件的符号检查确认未链接它们。

## 完成内容

1. 云台正式任务的 100 Hz 连续环形记录、故障前后冻结、只读 USB 分页与 PC 连续/冻结导出。
2. 严格日志解析、丢样/复位/数值/分页完整性检查、RMSE/峰值误差/饱和统计和明确阶跃条件下的响应分析。
3. 硬件记录检查器：目前发现 **81 项未确认**，非法配置项 0；这是预期未标定状态，不具备输出资格。
4. 独立拨弹盘核心：单发防重复、连续索引、限速限加速度、速度 PI、抗积分饱和、堵转有界恢复、失联和故障重授权。
5. PC 视觉数据生成/检查及真实生产控制链路离线回放。
6. 单索引许可、来源时效/健康、一次性预算预留、事务去重与明确 OFF 重授权。

使用入口：[云台记录与分析](../gimbal/recorder.md)、[拨弹及许可](../feeder/offline-control.md)、[视觉工具](../vision/offline-tools.md)。

## 本次验证

- 全新主机配置、编译及 **111/111 CTest 通过**。包含既有摩擦轮、双轴算法、CAN/MIT、遥控、BMI088、故障注入、USB、架构和增量构建回归。三组压力种子均从实际输出读取。
- **6/6 新核心 ASan/UBSan 检查通过**；范围在 JSON 中列明，并非所有固件/所有测试都经过 sanitizer。
- **8/8 ARM 配置通过**：三个正式应用及五个隔离组合。验证实际双轴调用链、观察版无 CAN TX、离线拨弹/许可没有链接进实机。
- feeder_control 与 fire_permission 另编译为 Cortex-M7 硬浮点对象，零编译诊断；没有组成新固件应用。
- 控制/协议/测试源码摘要：`c69446dded975dbbe83d488432578fd3990d3eeb4bb12d5f66ba41e8ebe543a5`（295 文件，范围见 JSON）。工具源码另存 SHA-256。
- 启动未就绪提前冻结记录的问题已修复并纳入实际 GimbalTask 回归；曾失败的测试不被描述成通过。记录器只在首次健康姿态/遥控、无故障后进入自动触发状态，开机前段继续记录。
- 关闭 USB 后同时去掉记录缓冲与采集工作，all-off 构建 BSS 从 **60,912 降到 40,384 字节**，减少 **20,528 字节**；默认 USB 开启版保留完整记录器。

| 正式固件 | text / data / bss 字节 | 输出门槛 |
| --- | --- | --- |
| gimbal_observe | 116516 / 352 / 79336 | 编译禁止 CAN TX |
| gimbal_controlled | 117060 / 352 / 79336 | 未标定配置禁止输出 |
| friction_bench | 133652 / 1512 / 52032 | 既有独立摩擦轮保护流程 |

没有测量实板 CPU 占用、IRQ 延迟、USB 实际吞吐、堆栈峰值或任务 WCET。记录器的 10 ms 间隔不能替代 2 ms 控制任务时序测量。

## 定量数据（全部为假设模型）

视觉输入以 20 ms 为周期，虚拟遥控在 3 s 切换 AUTO；统计 3.5 s 后有效双轴运行样本，对照最近收到的目标角度。默认使用现有 VirtualRuntimeConfig，速度前馈开启、加速度前馈关闭，Pitch 重力项默认未开启；本轮没有把假设模型的参数写到硬件配置。

| 视觉场景 | Yaw RMSE / 峰值 mrad | Pitch RMSE / 峰值 mrad | 力矩饱和比例 Y/P |
| --- | --- | --- | --- |
| 固定目标 | 16.647 / 85.814 | 5.365 / 29.663 | 0 / 0 |
| 匀速段 | 1.400 / 9.049 | 2.122 / 16.545 | 0 / 0 |
| 0.5 Hz 正弦 | 23.966 / 61.686 | 13.683 / 34.600 | 0 / 0 |
| 突然反向 | 6.545 / 28.314 | 4.248 / 17.922 | 0 / 0 |
| 正弦 + 40 ms 延迟 + 每5帧丢1帧 | 25.444 / 61.746 | 15.055 / 38.930 | 0 / 0 |
| **1.5 Hz 正弦** | **280.034 / 485.910** | **192.659 / 308.139** | 0 / 0 |

正常 8 s 场景通过生产 MIT 编码生成 4996 个力矩帧；目标丢失在 4500 ms 触发、CRC 破坏在 3980 ms 触发。两者后续正常数据恢复后仍停机，最终故障位 264（VISION + MOTOR），没有自动重启。

1.5 Hz 用例的跟踪效果明显不足：目标 Yaw 峰值角加速度约 17.8 rad/s²，而假设轨迹加速度上限为 5 rad/s²，约束存在冲突。故障测试通过只证明状态机行为，**不表示此频率下性能达标**。上述延迟指标相对已收到目标，不是曝光到当前真实目标的端到端误差。实际 PID、前馈与重力参数仍须实机标定。

拨弹 **24 组**惯量/负载/模式/通信扰动用例：首次索引完成时间 **578–918 ms**；相同单发 ID 持续 6 s 均只完成 **1** 次索引；连续模式 6 s 完成 **6–10** 次机械索引。该扫描的 effort 饱和比例为 0；另有永久堵转下限幅、积分限制、最多两次反转后故障锁定，以及短时堵转恢复测试。索引次数不是实际出弹数，更不是比赛射速验收。

日志分析器的阶跃测试使用已知合成轨迹，验证 90% 响应 80 ms、稳定 90 ms、零超调等计算；这仅是分析器的数值测试，不是云台阶跃性能。已有双轴算法/虚拟硬件性能扫描仍由原回归入口执行，本轮未据此重调正式 PID。

## 复现命令

在仓库根目录执行：

```bash
python3 tests/verify_offline.py --jobs 8 --output build/recheck-host
cmake -S tests -B build/host-tests
cmake --build build/host-tests -j8
python3 tools/offline/extension_report.py --output build/recheck-extension-performance
python3 tools/gimbal/verify_firmware.py --jobs 8 --output build/recheck-arm
python3 tools/gimbal/check_profile.py docs/gimbal/hardware-profile.json --allow-incomplete
git diff --check
```

performance 输出目录必须新建；可更换路径重复执行。ARM 工具不在 PATH 时添加 `--gcc-path /你的/arm-none-eabi/bin`。不需要 programmer，也不需要任何串口设备。严格硬件检查去掉 `--allow-incomplete` 后当前应退出 2。

Sanitizer 复现：

```bash
cmake -S tests -B build/sanitized -DCMAKE_C_FLAGS='-fsanitize=address,undefined -fno-omit-frame-pointer -g' -DCMAKE_EXE_LINKER_FLAGS='-fsanitize=address,undefined'
cmake --build build/sanitized -j8 --target fire_feeder_contract fire_permission feeder_control feeder_simulation control_recorder vision_replay
ctest --test-dir build/sanitized -R '^(fire_feeder_contract|fire_permission|feeder_control|feeder_simulation|control_recorder|vision_offline_tool)$' --output-on-failure
```

原始证据位于 `build/offline-extensions-20261023`，固件产物位于 `build/gimbal_observe`、`build/gimbal_controlled`、`build/friction_bench`，没有上传 build 或真实设备日志。

## 完成层级与同步

- 本轮范围的软件开发完成；离线回归通过；STM32 ARM 构建通过。
- 实物总线、IMU 方向、DM4310 参数、拨弹机构和电调、实际 USB 时序、裁判系统预算适配、真实联合运行均等待硬件验证。
- 比赛性能未验证；1.5 Hz 假设场景还明确存在较大跟踪误差。
- 本地 Git 分阶段提交已保留。GitHub HTTPS 无终端凭据，SSH 认证也失败，远端推送未成功；没有强推、重写历史或把 API 新建提交冒充本地提交同步。完成 Git 登录后执行 `git push -u origin codex/gimbal-dual-control`。
- 长期约定同步到 [AGENTS.md](../../AGENTS.md) 与 [开发状态](../development-status.md)。用户文件 pelican_bike.html 保持原位且不入提交。
