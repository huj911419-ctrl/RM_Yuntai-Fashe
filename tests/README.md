# 控制代码主机测试

模块开关测试新增遥控/电机分离、IMU 原始采集、采集关闭、三种单轮、整组关闭、VOFA/到位监测关闭、USB/板级诊断/事件关闭及 BSP 接收发送隔离。配置与验证顺序见 [模块开关](../docs/architecture/module-switches.md)。

统一入口只需要主机 GCC/Clang、CMake 3.21+ 和 Python 3，不需要 STM32 SDK、串口或电机。
使用主机编译器，不是 `arm-none-eabi-gcc`。

## 一次验证，自动清理构建文件

推荐运行独立入口；在工程根目录执行：

```powershell
python tests/verify_offline.py `
  --compiler 'D:/CLion/CLion 2025.3.2/bin/mingw/bin/gcc.exe' `
  --make 'D:/CLion/CLion 2025.3.2/bin/mingw/bin/mingw32-make.exe' `
  --generator 'MinGW Makefiles' --jobs 6
```

Linux 默认主机工具链可直接运行 `python3 tests/verify_offline.py --jobs 8`。
脚本自动把显式提供的编译器目录加入本次子进程 PATH，不修改系统设置。

- 在系统临时目录创建唯一构建目录；成功后校验路径和所有权标记，再删除本次目录。
- 失败时保留构建现场；加 `--keep-build` 可让成功运行也保留现场。
- 每次报告放在 `.scratch/offline-verification/<时间-唯一编号>/`：Markdown、JSON、CTest XML 和阶段日志。
- `--output <目录>` 可改报告位置。报告记录源码摘要、执行命令和测试状态；压力种子仅从 CTest 实际输出提取，未执行时不会列出默认种子。
- 不运行任何刷写工具，不连接串口，不更改电机 ID、PID 参数或生产配置。

验证范围、缺陷记录和后续步骤见 [双轴离线验证记录](../docs/gimbal/validation.md)；本次回归接线与文档清理见 [2026-10-22 维护记录](../docs/architecture/maintenance-20261022.md)。

## 需要保留构建目录时

Linux/具备默认主机构建工具的环境：

```sh
cmake -S tests -B build/host-tests
cmake --build build/host-tests --parallel
ctest --test-dir build/host-tests --output-on-failure
```

当前 Windows 机器示例（工具路径仅在命令行提供，没有写死到 CMake）：

```powershell
$env:PATH = 'D:\CLion\CLion 2025.3.2\bin\mingw\bin;' + $env:PATH
cmake -S tests -B build/host-tests -G 'MinGW Makefiles' `
  '-DCMAKE_C_COMPILER=D:/CLion/CLion 2025.3.2/bin/mingw/bin/gcc.exe' `
  '-DCMAKE_MAKE_PROGRAM=D:/CLion/CLion 2025.3.2/bin/mingw/bin/mingw32-make.exe'
cmake --build build/host-tests --parallel 6
ctest --test-dir build/host-tests --output-on-failure
```

更换生成器或编译器时使用另一个构建目录。各模块原有 `run_tests.ps1 -Compiler <path>` 也继续有效。

| 测试 | 验证内容 |
| --- | --- |
| virtual_parameter_sweep / virtual_metrics | 117个完整链路工况、确定性重放、前馈/负载/遥控曲线对比及指标语义；[报告](../docs/gimbal/offline/performance.md) |
| dual_runtime_contracts / dual_task_integration | 实际双轴驱动握手、正式 GimbalTask、同批停用、发送故障与参考会话 |
| dual_port_observe / dual_port_controlled / dual_hardware_profile | 真 BSP + 假HAL，观察编译禁止、成对发送、RX溢出、未标定零发送 |
| dual_imu_application / dual_imu_raw / dual_imu_off | 新 IMU 任务适配与共享传感器/姿态核心、原始/关闭隔离 |
| gimbal_servo / dual_gimbal | 双轴核心：轨迹/松杆保持、P/PI、前馈、最终输出抗饱和、坐标、模式、限位、故障锁定；未配置入口拒绝运行 |
| dual_gimbal_inputs / dm_mit | DBUS 双轴映射；原 34 字节视觉协议兼容、序号/时效/目标丢失保留；MIT 纯力矩位编码、缩放和边界 |
| dual_gimbal_simulation / gimbal_metrics | 实际 C 核心+MIT 编码+明确的合成模型；SI 日志误差/阶跃指标；[复现与实机限制](../docs/gimbal/validation.md) |
| vofa | 分包/粘包、非法输入、超时、回执、小端波形编码 |
| friction_profile | 固定格式、跨语言 CRC、一整条记录逐字节损坏、有限数值与范围 |
| profile_service | 冻结快照、完整事务、错误 token/CRC、超时/回绕、排队与生效、修订冲突 |
| parameter_store | 双槽存储，1666 个字节边界中断位置、逐字节损坏、IO 错误、代次冲突 |
| profile_client | 电脑 JSON 文件和模拟串口：24 项 Python 测试，无 pyserial/硬件要求 |
| switch_parameters_off | 关闭完整参数包，原有逐项调参正常；真实摩擦轮应用另验证导入不会启动电机 |
| text_console | 有界行队列、发送堵塞、分包命令、溢出/非法输入、时间回绕和会话隔离 |
| runtime_history | 调用间隔、计数饱和、首次/变化事件、去重、覆盖、时间/序号回绕、多实例与同步快照 |
| yaw_angle | 角度外环的限速/限加速度、防积分饱和、多圈/参考变更、失联与故障锁定；另含非实测的简化动态模型 |
| usb_console_port | 真实 CDC 适配 + USB 替身：未枚举、异步缓冲寿命、RX 先复制再重装、断线和 DTR |
| diagnostics | 真实只读命令和两套报告：未配置/无数据/过期语义、整份报告/事件历史容量、周期跳过和重连横幅 |
| speed_ready | 最终目标到位、连续时间、迟滞、样本间隔、方向/目标变化 |
| attitude | 静止零偏/倾斜初始化、轴映射、已知旋转、多圈 Yaw、奇异位置、时序和非有限数据 |
| bmi088_sensor | 真实传感器协议：配置回读、dummy 字节、SI/负温度、无新数据及错误锁定 |
| imu_port | 真实 SPI 适配 + HAL 替身：片选、有限超时、错误传播与缓冲区保护 |
| control_stress + 两个种子变体 | 每个种子 10 万步控制、1 万次 VOFA 轮询、50 万随机 DBUS 字节；数值边界和故障约束 |
| friction_configured | 真实 DJI 驱动/PID + 模拟 HAL：电流分组、方向、到位、调参、初次停机确认 |
| friction_unconfigured | 默认 ID 未配置时不注册、不驱动 |
| friction_usb_syntax | USB 数字分隔符、无符号整数回绕、浮点溢出/下溢；拒绝输入不排队、不应用参数、不续期 |
| firmware_incremental_build | POSIX + GNU Make：真实 Makefile 配合模拟工具，验证开关/优化/工具切换、链接脚本/目标列表变化、重复构建和应用隔离；不执行烧录 |
| offline_report | 报告只列实际执行的压力种子，区分失败/跳过；空结果不冒充默认种子已运行 |
| architecture_boundaries | 可移植代码不引入 HAL/RTOS/驱动内部依赖；命令源不控制电机、执行核心不解析遥控 |

`portable_control` 构建时没有 HAL/RTOS/vendor include 路径，使用 C11 严格警告。
摩擦轮集成测试使用真实 DJI 驱动；仅对功能裁剪后未调用的测试辅助函数和日志桩丢弃参数造成的未使用告警做局部豁免，其余警告按错误处理。
CMake 会拒绝没有构建目标的 `tests/**/test_*.c`，避免清理清单时静默遗漏现有测试；新增目标仍需显式注册 CTest 命令。
架构检查只覆盖新维护的控制边界，不要求一次性重写整个旧工程；新增可移植模块时应更新检查范围。

固件仍使用根 Makefile，分别运行 `make -f Makefile.gimbal`、`make -f Makefile.gimbal-control` 和 `make -f Makefile.friction`。

构建依赖回归在 Linux/macOS 检测到 Make 时加入 CTest，也可以单独运行
`python tests/build_system/test_incremental.py`；脚本确认 GNU Make 后在临时目录执行并自动清理。
它验证增量构建决定，不代替上述三种 ARM 固件编译。

`yaw_angle`、`dual_gimbal_simulation` 和 `virtual_gimbal` 系列使用明确标注的合成模型；其他协议/应用测试仅验证软件契约。
合成模型未辨识真实电机，也不覆盖电气故障、真实 IRQ 延迟、串口 DMA 或 IMU 姿态误差。
通过测试不代表已经完成实机控制验收。

## 删除验证内容

正式固件 Makefile 不引用 `tests/` 或 `.scratch/offline-verification/`。
成功运行的临时构建已由脚本删除；报告目录可以单独删除，不影响固件。
此前手动创建的 `build/host-tests/` 也仅用于主机验证。
保留 `tests/` 源码作为后续维护的回归入口；只清理明确不再需要的构建产物和旧报告。

离线扩展测试：`control_recorder`、`recorder_tools`、`hardware_record_checker`、`feeder_control`、`feeder_simulation`、`fire_permission`、`fire_feeder_contract`、`vision_offline_tool` 及 `dual_task_usb_off`。量化数据与复现命令见 [扩展交付报告](../docs/offline/extensions-20261023.md)。
