# 摩擦轮任务记录器交付与验证

2026-10-23；代码提交 `797cb07`。接口和使用命令见 [记录器说明](../friction-scope.md)，完整机器可读证据见 [JSON 报告](friction-scope-20261023.json)。

正式摩擦轮任务已接入 256 条、标称 1 ms 的有界记录；首次健康输入后才自动触发运行故障，保留 64 条后续记录后冻结。增加 scope 只读分页和显式诊断冻结，PC 导出原始文本/CSV/JSON。控制器来源、命令租约、参数和故障恢复逻辑保持独立；冻结不停止电机。

## 执行结果

| 项目 | 实际结果 |
| --- | --- |
| 完整主机回归 | **121 / 121 通过** |
| ARM 构建配置 | **9 / 9 通过**；三个正式应用与六个功能开关组合 |
| ASan + UBSan | **5 / 5 通过** |
| Python 分页/假串口/分析测试 | **7 个测试方法通过** |
| 记录器 RAM | **39,992 B**，USB/摩擦轮关闭时裁掉 |
| 摩擦轮 text/data/bss | **137028 / 1512 / 92024 B** |
| 云台观察 text/data/bss | **116516 / 352 / 79336 B**，未变 |
| 云台待标定控制 text/data/bss | **117060 / 352 / 79336 B**，未变 |

编译器 -fstack-usage 给出 MotorTask/FrictionTask/PublishTelemetry/FrictionRecorderPush 分别 16/176/472/184 B，合计 **848 B**；USB 分页函数 FrictionRecordCommand 为 **320 B**。这是编译器静态帧信息，不是实机栈高水位/总调用峰值或执行耗时。

生产格式夹具的 3 条快照跨度 **2 ms**，最大间隔 **1 ms**；三轮反馈时间戳各仅变化 **1 次**。每轮目标/反馈合成值 1000/999.125 RPM，对应 **RMSE 0.875 RPM、峰值误差 0.875 RPM、触限样本比例 0**。这些数据只验证保真和分析公式，不能当作电机调参效果。

实际 FrictionTask 配合模拟 CAN 验证：启动等待反馈不提前冻结，环形覆盖正确，driver 故障触发后冻结，恢复反馈/新 RUN 不解除控制故障，手动冻结不发新的电机命令也不改变使能。另覆盖浮点无效值/整数边界、页截断/重复/漏失、错误固件、重置迹象、同毫秒故障事件以及 USB 关闭裁剪。

## 复现

```bash
python3 tests/verify_offline.py --jobs 8 --output build/scope-regression
python3 tools/gimbal/verify_firmware.py --jobs 8 --output build/scope-arm
cmake -S tests -B build/host-tests
cmake --build build/host-tests -j8
ctest --test-dir build/host-tests -R 'friction_(recorder|scope|usb_log)' --output-on-failure
build/host-tests/friction_usb_log --scope-sample build/scope-fixture.txt
python3 tools/friction/scope.py build/scope-fixture.txt \
  --output build/scope-fixture.json --csv build/scope-fixture.csv
```

Sanitizer 与静态栈检查：

```bash
cmake -S tests -B build/scope-sanitized \
  -DCMAKE_C_FLAGS='-fsanitize=address,undefined -fno-omit-frame-pointer -fno-pie' \
  -DCMAKE_EXE_LINKER_FLAGS='-fsanitize=address,undefined -no-pie'
cmake --build build/scope-sanitized \
  --target friction_recorder friction_configured friction_usb_log -j8
ctest --test-dir build/scope-sanitized \
  -R '^(friction_recorder|friction_scope_fault|friction_scope_manual|friction_usb_log|friction_scope_tools)$' --output-on-failure
make ROBOT=friction_bench BUILD_DIR=build/scope-stack OPT='-Og -fstack-usage' -j8
```

原始本地记录位于 `build/friction-scope-20261023/`；不提交编译目录、原始设备日志或用户文件。

## 完成层级

- 软件：本阶段的正式任务记录、USB 协议、PC 导出/分析、回归与说明已完成。
- 离线：上述主机/模拟与错误路径测试通过。
- STM32：ARM 构建通过，记录链路实际进入摩擦轮应用；两个云台未合并。
- 硬件：未连接、未烧录、未驱动；调度、临界区耗时、栈余量、USB 吞吐和实际反馈频率待测。
- 比赛：电机性能、弹速与散布未验证；IRQ 级滤波前原始数据仍未记录，不能把任务快照当原始 CAN 帧。

GitHub 推送已尝试，仍因本机缺 HTTPS Git 凭据失败。本地提交保留；未强推或改写历史。AGENTS.md 与 development-status.md 已同步。
