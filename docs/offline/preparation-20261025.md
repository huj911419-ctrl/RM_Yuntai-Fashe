# 离线准备交付与验证 · 2026-10-25

本轮软件开发与离线验证完成；STM32 编译通过。实机验证、物理标定和实际比赛性能仍待完成。没有连接设备、烧录或发送实机运行指令，云台与摩擦轮继续独立，没有变更生产调参或硬件确认状态。

## 本轮交付

1. 有界试验核心 module/bench_trial：最多 16 段 RPM 计划、总时长/命令/反馈/温度/任务保护，故障或结束后需新的健康 OFF 才能再次开始。
2. 三轮虚拟环境：真实 FrictionTask → DJI PI → CAN 指令 → 假设动力学 → CAN 反馈 → 真实解析/滤波，新增 12 组对比、7 类故障及 1 个触限压力工况。
3. 独立预算账本 module/fire_budget：新快照/通信恢复/OFF 不退款；未被上游因果结算的预留持续扣除；重复事务不产生第二份额度。实机裁判规则/协议并未假填。
4. 文件模型拟合：先检查单位、同步、方向、完整性和激励，再拟合动力学比值并用保留窗口验证；只生成报告，不回写参数。
5. 增补自动回归与证据指纹。统一验证现在将 tools/ 的 Python 分析代码也计入指纹，避免只记录固件源码却遗漏分析工具版本。

接口、运行边界和具体示例见 [离线试验/拟合](../friction-trials.md)及 [预算账本](../feeder/budget-ledger.md)。新核心只在离线库及独立 ARM 对象中存在，正式固件未链接它们。

## 实际测试结果

- **137/137 CTest 通过**，含已有双轴、遥控、视觉、通信、故障和构建边界回归。
- **15/15 ASan+UBSan 检查通过**，含新核心、预算组合、10 个虚拟场景和两个 Python 工具测试入口；Python 分别执行 4 / 5 个测试方法。
- **9/9 ARM 构建及隔离检查通过**；6 个离线核心另通过 Cortex-M7 hard-float 对象编译。新功能没有进入三个正式应用，固件 text/data/bss 与本轮前一致。
- 预算测试在 10,000 次来源更新中保持未结算扣除；组合用例 401 次快照、3 次预留、3 次机械索引，未把机械索引当作确认弹丸。
- 回归发现并修正新试验核心的重复 OFF 续租行为；增加实际已运行三轮后再注入故障的断言，避免测试在未启动状态下空过。

## 假设三轮性能对比

以下是仿真数据，**不是实测电机数据或实机参数建议**。阶段目标为 1000→3000→1000 RPM；含斜坡。配置 0/1/2 的 (Kp,Ki,ramp) 为 (0.5,0.1,500)/(0.8,0.3,1000)/(1.2,0.6,2000)，增益沿用 degree/s、秒单位，ramp 为 RPM/s。三参数同时改变，不能单独归因。

RMSE 和峰值合并有效运行段、三轮，相对每周期斜坡参考；超调相对于段终点。响应/稳定时间列仅展示首段 F1；全部逐段逐轮数据在 JSON。稳定要求到达参考且误差处于 max(10 RPM,2%) 内至少 200 ms，并保持到段末。

| 配置 | 惯量倍数 | 延迟/噪声/丢帧/负载扰动 | RMSE RPM | 峰值 RPM | 最大超调 RPM | 首段响应 ms | 首段稳定 ms |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: |
| 0 | 1 | 无 | 43.722 | 61.527 | 0.000 | 1908 | 2314 |
| 1 | 1 | 无 | 31.247 | 55.505 | 0.514 | 950 | 1050 |
| 2 | 1 | 无 | 27.414 | 67.521 | 6.504 | 480 | 533 |
| 0 | 2 | 无 | 67.725 | 87.505 | 0.000 | 1958 | 2255 |
| 1 | 2 | 无 | 54.614 | 100.638 | 24.525 | 982 | 1104 |
| 2 | 2 | 无 | 51.093 | 125.520 | 30.348 | 504 | 578 |
| 0 | 1 | 有 | 42.294 | 103.087 | 0.000 | 1905 | 2328 |
| 1 | 1 | 有 | 28.509 | 79.784 | 1.970 | 943 | 1038 |
| 2 | 1 | 有 | 23.302 | 71.965 | 8.147 | 474 | 520 |
| 0 | 2 | 有 | 66.060 | 109.534 | 0.000 | 1954 | 2246 |
| 1 | 2 | 有 | 51.946 | 101.673 | 26.101 | 976 | 1093 |
| 2 | 2 | 有 | 47.164 | 117.140 | 32.030 | 498 | 564 |

这些普通工况触限比例均为 0，控制周期异常计数为 0。扰动工况的部分 RMSE 反而较低，是这组模型、滤波和参考的计算结果；不意味着真实延迟会改善操作手感。各模型的惯量、阻尼、摩擦、指令到扭矩换算与 20 ms 驱动看门狗均明确标为假设，详见说明。

另有 0.16 Nm 超载压力用例：第二段 F1 **RMSE=2820.568309 RPM、峰值=2998.515367 RPM、触限比例=100%**，响应/稳定时间为 null；输出和积分被限幅，试验结束时失能。此用例验证有界性，**跟踪性能不合格**，未把无软件故障当作通过性能验收。

## 故障与恢复

在 t=1500 ms、三轮已运行后注入故障，失效窗口结束后继续送正常反馈和旧 ON；试验保持锁定、不会恢复使能。下表为试验核心锁存延迟；CAN 发送失败/过温的底层控制器在注入周期先失能，试验核心下一周期读到故障。时间是模拟时间，不是实板测得延迟。

| 工况 | 锁存延迟 ms | trial_fault | controller_faults | 周期异常数 |
| --- | ---: | ---: | ---: | ---: |
| feedback_loss | 25 | 4 | 0 | 0 |
| can_enqueue_failure | 1 | 16 | 32 | 0 |
| overtemperature | 1 | 24 | 8 | 0 |
| task_gap | 10 | 32 | 0 | 1 |
| lease_loss | 0 | 2 | 0 | 0 |
| abort | 0 | 64 | 0 | 0 |
| numeric_feedback | 0 | 4 | 0 | 0 |

这些故障入口的掩码与单位记录在头文件/JSON。硬件总线失效后实际停转和驱动看门狗行为未验证；软件失能不保证机械瞬停。

## 拟合算法验证

从独立生产链路仿真输出中选取连续运动段，共 11351 样本；396 个训练积分窗口、171 个保留窗口。使用同步真值及实际 CAN 量化后的整数指令，避开模型不包含的启动静摩擦。没有把浮点 PID 输出冒充已编码指令。

| 比值 | 假设真值 | 拟合结果 |
| --- | ---: | ---: |
| a=扭矩换算/J，rad/s²/raw | 0.5 | 0.500000000195 |
| b=阻尼/J，1/s | 0.4 | 0.400000000102 |
| c=摩擦/J，rad/s² | 20 | 20.000000043318 |

保留窗口的速度增量 RMSE **4.02374166389e-08 rad/s**；这是已知模型下的数值回归验证，不是实机测量精度、自由预测或标定证明。真实数据还需确认反馈时钟、指令到达、坐标、传动与信号滤波。工具拒绝缺口、坏数值、零/共线激励和未确认元数据；默认模板不可直接用于实机拟合。

## ARM 构建

| 配置 | text B | data B | bss B |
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

三个正式应用的 ELF/HEX/BIN 仍在 build/friction_bench、build/gimbal_observe、build/gimbal_controlled。观察版无 CAN TX，新离线试验/预算模块未链接；编译成功不解除硬件输出门槛。6 个离线对象为 bench_trial、fire_budget、feeder_control、fire_permission、shot_measurement、shot_tracker。

## 复现命令

在仓库根目录执行；输出目录/报告必须使用新路径，不覆盖已有证据。

```bash
cmake -S tests -B build/host-tests
cmake --build build/host-tests -j8
ctest --test-dir build/host-tests --output-on-failure
python3 tests/verify_offline.py --jobs 8 --output build/my-preparation-checks/host
python3 tools/friction/run_virtual_trials.py --output build/my-preparation-checks/trials
python3 tools/friction/identify_model.py build/my-preparation-checks/trials/model-input.csv --metadata build/my-preparation-checks/trials/model-metadata.json --output build/my-preparation-checks/trials/model-fit-repeat.json
python3 tools/gimbal/verify_firmware.py --jobs 8 --output build/my-preparation-checks/arm
python3 tools/offline/verify_portable_arm.py --output build/my-preparation-checks/portable-arm
cmake -S tests -B build/my-preparation-checks/sanitized -DCMAKE_C_FLAGS='-fsanitize=address,undefined -fno-omit-frame-pointer -fno-pie' -DCMAKE_EXE_LINKER_FLAGS='-fsanitize=address,undefined -no-pie'
cmake --build build/my-preparation-checks/sanitized --target bench_trial fire_budget fire_budget_contract friction_virtual -j8
ctest --test-dir build/my-preparation-checks/sanitized --output-on-failure -R '^(bench_trial|fire_budget|fire_budget_contract|friction_virtual_[0-9]|friction_virtual_tools|friction_model_identification)$'
```

完整主机报告：`build/offline-preparation-20261025/host-final/20261025T040801Z-8583d950/report.json`。源码/测试/分析工具指纹：`448fbfb413fb277b3e86ed7c4d69b93817c323c74d90a04bbed42017080d1748`，共 342 个文件。产物及数据文件 SHA-256、完整逐段指标、故障结果见 [同名 JSON](preparation-20261025.json)。

## 后续边界

仍未实现或确认：实机试验适配与急停/输出门槛接入、经验证时钟的 IRQ 全速原始记录、真实裁判报文/规则换算/结算因果绑定/跨复位持久化、光电捕获 BSP 与迟到事件排空、真实拨弹驱动和物理标定。软件里的假设模型可重复运行，不能替代上述硬件与协议确认。实际 USB 吞吐、控制/IRQ 耗时、动态栈高水位和比赛性能仍待实测。
