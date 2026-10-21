# USB 诊断软件验证记录

验证执行于 2026-10-21 至 2026-10-22。范围：独立云台的原生 USB 分项排障、被动 CAN 缓存、电脑只读采集工具；保持摩擦轮固件独立。机器记录、构建命令、产物 SHA256 和本轮源文件 SHA256 见 [usb-validation.json](usb-validation.json)。

## 实际执行结果

| 验证 | 结果 | 说明 |
|---|---|---|
| 全部 CTest | 94/94 通过，15.56 s | 包含现有双轴、摩擦轮、协议、IMU、USB、架构边界和仿真；不是 94 次硬件测试 |
| 新电脑采集/命令过滤 | 7 个 Python unittest 通过 | CTest 中算 1 项；假字节传输，不打开设备 |
| AddressSanitizer + UndefinedBehaviorSanitizer | 7/7 通过，0.11 s | 诊断正常/模块关闭/USB关闭、真实任务组合、运行层、观察/控制端口 |
| 虚拟云台参数矩阵 | 117 工况通过 | 固定种子 20261021；重复结果完全一致；模型回归边界通过 |
| 与原有仿真证据对比 | 117/117 一致 | 每工况 metrics、summary、轨迹 CSV SHA256 均与原有 performance.json 相同 |
| ARM 构建 | 8/8 通过 | 3 个正式应用及 5 个模块开关组合；本轮增量编译日志无警告 |
| ARM 调用链/发送门槛 | 通过 | 实际 ControlTask → GimbalTask → DualRuntimeStep → DualGimbalStep；观察版无 HAL CAN TX 符号 |

所有电机/IMU/串口的主机测试替身只在测试中存在。未开启真实串口、未执行烧录、未发送真实电机指令，未填写硬件待确认参数。

新增测试覆盖：配置未完成、未知 ID、无数据/数据过期、旧 ON 位、遥控通道、原始 CAN 缓存轮换、查询不消费控制队列或故障、NaN/Infinity/极值的有界打印、完整报告结尾、发送背压、重新建立 USB 会话、模块关闭、危险/跨应用命令拒绝。采集测试覆盖类型不符、UTF-8 分包、部分写入、超时、BUSY、报告不完整、尾部错误、截断、超长行和新固件横幅中止。

收尾新增的输入同步检查另行通过 `text_console` 与 `usb_capture`：工具先作废旧半条输入，实际固件文本解析器确认它未被执行；同步写入不完整时停止且不继续查询。

诊断测试链接真实控制台和应用查询代码，仅替换输入快照/字节传输；不提供电机发送、使能、标定等函数供诊断调用。任务组合测试另外运行真实 `GimbalTask` 和虚拟双轴，确认发布的原始遥控、反馈计数、配置和视觉状态正确。

## 编译产物

编译器：GNU Tools for STM32 14.3.1。下表为 GNU `size` 的字节数，不是运行时栈水位。

| 构建 | text | data | bss |
|---|---:|---:|---:|
| gimbal_observe | 114132 | 352 | 58808 |
| gimbal_controlled | 114700 | 352 | 58808 |
| friction_bench | 133668 | 1512 | 52032 |
| observe_all_off | 79308 | 100 | 40384 |
| observe_remote_only | 103780 | 352 | 58424 |
| observe_raw_imu | 114164 | 352 | 58808 |
| observe_vision_off | 114052 | 352 | 58808 |
| controlled_pitch_off | 114732 | 352 | 58808 |

正式产物在 `build/gimbal_observe/`、`build/gimbal_controlled/` 和 `build/friction_bench/`，文件为 `Meta-Embedded-NG-<profile>.elf/.hex/.bin`。其余开关组合在 `build/isolated/`。仅生成产物，未装载到开发板。

## 复现命令

在仓库根目录执行，全程不需要板卡：

```bash
cmake -S tests -B build/host-tests
cmake --build build/host-tests -j8
ctest --test-dir build/host-tests --output-on-failure --output-junit usb-results.xml
python3 tests/diagnostics/test_usb_capture.py

# 仅新增查询、字节传输和真实运行入口相关项
ctest --test-dir build/host-tests \
  -R 'dual_usb|dual_port|dual_runtime_contracts|dual_task_integration|usb_capture' \
  --output-on-failure

# 可在自己的电脑指定 ARM GCC 目录；此脚本不会调用烧录器。
python3 tools/gimbal/verify_firmware.py \
  --gcc-path /home/hjj/.local/share/stm32cube/bundles/gnu-tools-for-stm32/14.3.1+st.2/bin \
  --output build/usb-diagnostics-firmware
```

本轮 ASan/UBSan 构建参数与选择的测试如下：

```bash
cmake -S tests -B build/host-sanitized \
  -DCMAKE_C_FLAGS='-fsanitize=address,undefined -fno-omit-frame-pointer' \
  -DCMAKE_EXE_LINKER_FLAGS='-fsanitize=address,undefined'
cmake --build build/host-sanitized -j8 --target \
  dual_usb_diagnostics dual_usb_disabled_modules dual_usb_off \
  dual_port_observe dual_port_controlled dual_runtime_contracts dual_task_integration
ctest --test-dir build/host-sanitized \
  -R '^(dual_usb_diagnostics|dual_usb_disabled_modules|dual_usb_off|dual_port_observe|dual_port_controlled|dual_runtime_contracts|dual_task_integration)$' \
  --output-on-failure --output-junit usb-sanitized-results.xml
```

完整 CTest 会重新生成 `build/host-tests/virtual-sweep/performance.json` 及 CSV。之前的[性能报告](offline/performance.md)保留，未用本次诊断开发覆盖旧记录。

## 完成层级

- **软件开发完成**：本轮 USB 分项诊断、两类应用身份隔离、只读采集、自动测试和排障手册已接入。
- **离线测试通过**：上述主机、模拟、内存检查通过；假模型参数没有变成硬件参数。
- **STM32 编译通过**：3 个正式应用及开关组合已产出固件，观察版发送门槛通过链接检查。
- **等待硬件验证**：USB 枚举/拔插、USB 压力下的控制周期、IRQ/快照复制临界区耗时、任务栈余量，以及实际接线、CAN、IMU和电机反馈均未实测。新增运行快照包含配置，复制量增加；静态内存已编译验证，实时裕量需上板测量。
- **实际比赛性能未验证**：不能从模拟轨迹不变或串口文本测试通过推断比赛效果。

有硬件后的操作入口见 [USB 排障手册](usb-troubleshooting.md)，标定与未确认参数仍按[实机清单](commissioning.md)执行。
