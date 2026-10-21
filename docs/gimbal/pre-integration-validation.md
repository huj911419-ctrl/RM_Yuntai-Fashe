# 双轴验证与实机联调准备

记录更新：2026-10-21。所有本轮执行均在 Linux 主机进行，没有打开硬件串口、连接 ST-Link、烧录或发送电机运动指令。

## 已执行结果

| 层次 | 修改前 | 本轮结果 | 能证明什么 |
| --- | --- | --- | --- |
| 主机 CTest | 68/68 通过 | 74/74 通过 | 原有回归和新增控制/协议/故障/指标计算行为 |
| 云台 ARM 编译 | 通过 | 通过 | H723 编译/链接；新核心参与编译，当前任务仍是 Yaw 速度模式 |
| 摩擦轮/旧步兵 ARM 编译 | 本轮前未重新测 | 均通过 | 共享视觉/CRC 接口调整未破坏构建 |
| 隔离配置 ARM 编译 | — | remote-only、yaw-only、all-off、authority-off 均通过 | 构建资源隔离；运行隔离另由现有替身测试覆盖 |
| 合成模型 | — | 同一 C 核心四组 A/B 均完成 | 规定模型/输入下数值及保护约束；不代表实机性能 |
| 实物 CAN/DBUS/IMU 通信 | 无本轮记录 | 未执行 | 无实物通信结论 |
| 实物双轴运动/限位/温升 | 无本轮记录 | 未执行 | 无实机控制性能结论 |
| 真实视觉跟踪 | 无本轮记录 | 未执行 | 无端到端延迟/命中或比赛性能结论 |

构建工具为 GNU Tools for STM32 14.3.1，本机目录如下。主机测试用 `/usr/bin/gcc`，不是交叉编译器。

```bash
cmake -S tests -B build/host-tests
cmake --build build/host-tests --parallel 8
ctest --test-dir build/host-tests --output-on-failure

export GIMBAL_ARM_BIN=/home/hjj/.local/share/stm32cube/bundles/gnu-tools-for-stm32/14.3.1+st.2/bin
make -f Makefile.gimbal -j6 GCC_PATH="$GIMBAL_ARM_BIN"
make -f Makefile.friction -j6 GCC_PATH="$GIMBAL_ARM_BIN"
make ROBOT=infantry -j6 GCC_PATH="$GIMBAL_ARM_BIN"
```

各镜像位于 `build/gimbal_bench/`、`build/friction_bench/`、`build/infantry/`，文件名为
`Meta-Embedded-NG-<robot>.elf/.hex/.bin`。工程没有 flash target。
已找到本机 `~/.local/share/stm32cube/bundles/programmer/2.23.0/bin/STM32_Programmer_CLI` 文件；
未调用它连接硬件。此前约定的 ST-Link/SWD/CubeProgrammer 工作流保留，本轮不执行烧录。

隔离编译复现（每个配置使用单独目录）：

```bash
make -f Makefile.gimbal -j6 GCC_PATH="$GIMBAL_ARM_BIN" BUILD_DIR=build/dual-check-remote-only \
  'BENCH_DEFINES=-DBENCH_ENABLE_YAW=0 -DBENCH_ENABLE_IMU=0 -DBENCH_ENABLE_ATTITUDE=0'
make -f Makefile.gimbal -j6 GCC_PATH="$GIMBAL_ARM_BIN" BUILD_DIR=build/dual-check-yaw-only \
  'BENCH_DEFINES=-DBENCH_ENABLE_REMOTE=0 -DBENCH_ENABLE_IMU=0 -DBENCH_ENABLE_ATTITUDE=0'
make -f Makefile.gimbal -j6 GCC_PATH="$GIMBAL_ARM_BIN" BUILD_DIR=build/dual-check-all-off \
  'BENCH_DEFINES=-DBENCH_ENABLE_USB=0 -DBENCH_ENABLE_BOARD_DIAGNOSTICS=0 -DBENCH_ENABLE_RTT_LOG=0 -DBENCH_ENABLE_EVENT_HISTORY=0 -DBENCH_ENABLE_REMOTE=0 -DBENCH_ENABLE_YAW=0 -DBENCH_ENABLE_IMU=0 -DBENCH_ENABLE_ATTITUDE=0 -DBENCH_ENABLE_COMMAND_AUTHORITY=0'
make -f Makefile.gimbal -j6 GCC_PATH="$GIMBAL_ARM_BIN" BUILD_DIR=build/dual-check-authority-off \
  'BENCH_DEFINES=-DBENCH_ENABLE_COMMAND_AUTHORITY=0'
```

本次执行日志在 `/tmp/fashejigou-baseline-*.log`、`/tmp/fashejigou-dual-*.log`；临时目录可能被系统清理。
主机明细另在 `build/host-tests/Testing/Temporary/LastTest.log`，可按以上命令重建。

## 新增覆盖与保护检查

| 测试 | 主要断言 |
| --- | --- |
| `gimbal_servo` | P/PI、最终限幅条件积分、重力/惯量、滤波、非法数值/溢出；摇杆曲线、加减速/反向、静止目标不随扰动漂移 |
| `dual_gimbal` | 上电禁止运行、回中 OFF 后启用、模式捕获、切轴/同批停止；遥控/IMU/电机过期、温度/速率、限位、NaN、参考编号、跟踪误差和时间异常；恢复数据不自启 |
| `dual_gimbal_inputs` | 真实 DBUS 位字段；原视觉报文兼容、CRC、分包、重复/乱序/回绕、丢失锁存、超时后新帧不掩盖失效、IMU 换参考拒绝 |
| `dm_mit` | Kp/Kd 精确零、固定已知位编码、方向/传动/力矩边界、401 个正负请求采样、反馈缩放/状态/ID、过期/未来时间和非法配置拒绝 |
| `dual_gimbal_simulation` | DBUS→双轴控制→实际 MIT 编码→量化解码→合成两轴模型；视觉由合成 DTO 提供，线协议另测 |
| `gimbal_metrics` | 已知日志的 RMSE/超调/响应/稳定时间；缺少测量字段时返回 null，拒绝 NaN/未标明数据类别 |
| 既有 `architecture_boundaries` | 新核心不依赖 HAL/RTOS；命令源不依赖控制器或电机内部实现 |

未将机械制动距离、真实电机热模型、实际电流上限、固件通信看门狗、SPI/CAN 最坏延迟伪装为已测项目。
上述软件保护必须与实物驱动保护配合；Pitch 失能后不会提供重力支撑。

## 可复现的 A/B 仿真

```bash
python3 tools/gimbal/run_simulation.py
python3 tools/gimbal/analyze.py build/gimbal-evidence/gravity_0_velocity_1.csv \
  --kind simulation --phase auto --output build/gimbal-evidence/metrics.json
```

四组使用相同 10 秒输入、2 ms 固定步长、100 Hz 合成视觉目标、手动正反向/松杆、AUTO 正弦跟踪和 Yaw 基座扰动。
假定惯量 0.02 kg·m²、阻尼 0.05 N·m·s/rad、Pitch 重力负载 `0.05*cos(theta)` N·m；有 MIT 量化，
没有经过辨识的电机、电流环、噪声、时延或温升模型。温度恒定 25°C、固定间隔和连续序号均为输入条件，不是测量结果。
仿真前馈速度来自理想目标导数，不代表实际视觉已经可靠提供两轴速度。

下表统计 AUTO 区间，包含切换瞬态；误差单位为 rad，积分为 N·m。原始 CSV 和完整 JSON 在 `build/gimbal-evidence/`，
保存的结果摘要见 [simulation-results.json](simulation-results.json)。

| 重力补偿 | 速度前馈 | Yaw 目标 RMSE | Pitch 目标 RMSE | Pitch 积分 RMS | Yaw 速度误差 RMS | Pitch 速度误差 RMS |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 关 | 关 | 0.069660 | 0.020175 | 0.053517 | 0.185436 | 0.046137 |
| 关 | 开 | 0.040548 | 0.004701 | 0.053205 | 0.259325 | 0.051665 |
| 开 | 关 | 0.069660 | 0.020967 | 0.010297 | 0.185436 | 0.041902 |
| 开 | 开 | 0.040548 | 0.005186 | 0.010626 | 0.259325 | 0.063410 |

四组 AUTO 饱和比例及故障次数均为 0。速度误差是内部速度环目标减测量，单位 rad/s，不能与角度误差互换。
这组模型下速度前馈降低角度误差，但部分速度环误差上升；重力补偿减少积分负担，却没有降低角度 RMSE。
因此没有把补偿默认启用，也没有据此宣称参数已优化。需更广的轨迹、工作角度及实机测试。

## 日志契约与验收指标

CSV 必需列见 `tools/gimbal/analyze.py:REQUIRED`。每轴时间必须严格递增，角度为同一连续参考下的 rad，
区分原目标 `target_rad`、轨迹参考 `reference_rad` 和测量 `measured_rad`；速率 rad/s、力矩 N·m、温度 °C。
`target_rate_rad_s` 记录内部速度环设定值。必须同时记录代码版本、参数版本、物理安装、模式、负载、供电与试验编号。

分析工具输出两种角度 RMSE、峰值、速度误差、饱和比例、力矩峰值、温度峰值、故障事件数。
可选 `integral_nm/gravity_nm` 支持补偿对照；`control_interval_ms` 必须来自 MCU 实测，日志采样间隔不能代替任务抖动。
`feedback_sequence` 是同一会话的 uint32 接收序号，结果 `feedback_sequence_gaps` 仅表示日志中未观察到的序号，
下采样也可能造成缺口，不能直接称为 CAN 线路丢帧。真实丢帧还需驱动 RX/溢出计数或可核对的发送序号。
缺字段就返回 null，不填 0 冒充已经测量。

对一段单独阶跃记录可加 `--step <发生时刻s> <初始角rad> <目标角rad> --tolerance <允许误差rad>`。
响应延迟定义为首次达到阶跃幅值 10% 的时间；稳定时间要求之后直到记录结束都在误差带内，报告观察截止时间。
它不是曝光到执行的端到端延迟，后者需要同步采样时钟和链路测量。暂未提供频响/相位自动辨识。
`--kind hardware` 仅是操作者对数据来源的声明，工具不会认证接线或试验真实性。

## 实机顺序（尚未执行）

1. 机械支撑 Pitch、准备独立停机手段；记录两台电机铭牌、固件与驱动器通信超时行为。双轴计划 CAN1，ID 留空待人工分配并检查全总线冲突。
2. 停用下核对电源、终端电阻、两电机参数读回、反馈轴定义与单位。禁止将当前单轴驱动原样复制两份抢占 CAN 回调。
3. 确认板卡是否随 Pitch 转动、IMU 轴向/正方向和校准；若只有 Yaw 随动，先设计并验证 Pitch 姿态来源，不能打开安装确认跳过。
4. 手动转动断电机构，记录编码器零位、外部传动比、方向、Pitch 硬边界与保留制动空间；建立连续 Yaw 与参考会话。
5. 完成唯一 CAN 所有者的 MIT 模式读回和使能/失能流程，验证上电、断线、错误帧、超时、驱动器故障均不会自动恢复。确认旧速度模式已停用。
6. 使用已确认的低输出限制，分别验证正负微小指令的反馈方向；再调速率环 P、I，观察振荡/噪声/饱和。方向不符立即撤销。
7. 接角度 P 与轨迹，测微调、大转向、急反向、松杆保持及不同负载；记录停止误差和重复性，随后核实基座扰动下的空间姿态响应。
8. 在多组 Pitch 角度辨识平衡力矩与零位，保持相同 PID/轨迹做重力开/关试验；比较偏差、积分、上抬/下压、超调与温升。
9. 在停用状态确认视觉单位、坐标、序号与会话；先角度跟踪，再对可靠速度做前馈 A/B；目标丢失/重现、模式切换、视觉重启都必须重新授权。
10. 固定参数版本/负载/温度/限幅/输入轨迹，重复阶跃、斜坡、多个频率正弦、反向与掉线试验，记录误差、超调、稳定时间、时延、抖动、温度和反馈计数；验收阈值应在试验前确定。数据支持后才辨识 J/B/摩擦、评估惯量前馈或 LQR/ESO。

烧录、真实运动与高输出调试仍需在硬件条件明确后单独安排；本记录没有把这些步骤标成已完成。
