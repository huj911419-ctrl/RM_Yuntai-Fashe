# 本轮软件集成验收记录

日期：2026-10-21。实现提交：`a47f81b`（本轮代码和自动化入口）。用户无实物；未烧录、未连接ST-Link、未发送真实电机指令。
此前“候选核心未接任务”的报告已归档为 [pre-integration-validation.md](pre-integration-validation.md)，不能与本轮运行集成混淆。

## 可重复执行的入口

从工程根目录执行，所有命令只在本地构建/仿真，不使用烧录工具：

```bash
cmake -S tests -B build/host-tests
cmake --build build/host-tests -j8
ctest --test-dir build/host-tests --output-on-failure -j8
python3 tools/gimbal/run_virtual_suite.py --binary build/host-tests/virtual_gimbal \
  --output build/virtual-gimbal-evidence --publish docs/gimbal/offline
python3 tools/gimbal/verify_firmware.py \
  --gcc-path /home/hjj/.local/share/stm32cube/bundles/gnu-tools-for-stm32/14.3.1+st.2/bin \
  --publish docs/gimbal/offline
```

其他机器把 `--gcc-path` 改成当地工具链，或 ARM GCC 已在 PATH 时省略。主机 CMake 使用本机 GCC，不使用 ARM GCC。
完整构建/源码摘要、日志和产物尺寸由 [offline/firmware.json](offline/firmware.json) 和 [offline/performance.json](offline/performance.json) 记录。
`--publish` 只更新文档报告；普通 CTest 不覆盖受版本控制的文档。

## 实际执行结果

- 全部 **113/113 CTest** 通过，含既有摩擦轮/参数/协议/架构/增量构建/压力测试。
- 完整虚拟硬件扫描 **117/117 工况** 通过运行/保护断言及模型回归阈值；包含于 `virtual_parameter_sweep` CTest，也独立生成交付报告。
- **24/24** 新运行层/任务/BSP/故障用例在 AddressSanitizer + UndefinedBehaviorSanitizer 下通过。
- **10/10 ARM 构建**通过：安全观察、待标定控制、旧单轴、摩擦轮、步兵，以及全关、仅遥控、原始IMU、无视觉、关闭Pitch隔离组合。
- ELF/反汇编校验正式任务调用新双轴核心；新镜像不含旧 YawRate/DmVelocity 或虚拟硬件实现。观察镜像没有链接 HAL CAN发送函数；全关没有链接USB初始化/IMU任务。
- 受影响的新双轴代码编译无警告；旧摩擦轮和步兵保留既有 unused 函数/变量警告，不将旧应用称为零警告。

结果文件 [offline/verification.json](offline/verification.json) 记录最后执行汇总；原始 CTest/JUnit/ARM日志保留于 `build/`，按命令可重建。

消毒器复现：

```bash
cmake -S tests -B build/host-sanitized -DCMAKE_BUILD_TYPE=Debug \
  '-DCMAKE_C_FLAGS=-fsanitize=address,undefined -fno-omit-frame-pointer' \
  '-DCMAKE_EXE_LINKER_FLAGS=-fsanitize=address,undefined'
cmake --build build/host-sanitized -j8 --target virtual_gimbal dual_runtime_contracts \
  dual_task_integration dual_port_observe dual_port_controlled
ctest --test-dir build/host-sanitized \
  -R '^(virtual_gimbal_baseline|virtual_fault_|dual_runtime_contracts|dual_task_integration|dual_port_)' \
  --output-on-failure
```

## 实际定量结果（仅假设模型）

完整表格含峰值、积分/转矩饱和、时序异常、故障响应、阶跃、遥控曲线和参数负载扫描，见 [性能报告](offline/performance.md)。

| 指标 | 基线 | 离线候选 |
|---|---:|---:|
| 0.5 Hz正弦 Yaw RMSE | 0.032029 rad | 0.018536 rad |
| 0.5 Hz正弦 Pitch RMSE | 0.023824 rad | 0.016331 rad |
| Yaw 0.3 rad阶跃超调 | 0.118432 rad | 0.018840 rad |
| Yaw 阶跃稳定（±0.01 rad） | 1.552 s | 0.582 s |
| Yaw 松杆停止（指定脚本） | 1.2 s观察窗未满足 | 0.472 s |
| Yaw 松杆后保持 RMSE | 0.027376 rad | 0.001703 rad |

候选只通过实验参数启用，未填入正式硬件配置。117工况包括不理想结果：高频目标、120 ms视觉延迟、纯三次曲线微调过弱等均保留。
当前基线轨迹限制对1 Hz以上目标已明显跟不上；未宣称本模型参数满足实际比赛需求。

15类故障每类在反馈恢复后逐周期检查325次，均未自动重新使能。应用撤权与模型电机OFF分开计时：
CAN发送故障2 ms撤权，但电机模型按假设看门狗82 ms后OFF；控制任务停顿时应用602 ms后检测，模型82 ms后OFF。
实际硬件的看门狗、急停、发送完成和IWDG复位尚未验证，不能把这些模型时间当真实安全保证。

## 完成状态

| 项目 | 状态 |
|---|---|
| 软件开发：双轴运行/输入/模式/轨迹/P-PI/前馈/MIT/反馈/故障/诊断 | 完成当前明确的软件范围，真实任务已接入 |
| 离线测试 | 通过上述可重复测试；假设模型限制已记录 |
| STM32编译 | 上述10种组合通过，ELF/HEX/BIN已生成 |
| 硬件验证 | 等待实物；ID/缩放/方向/限位/IMU安装/视觉口仍未确认 |
| 实际比赛性能 | 未验证，需真实控制带宽、负载/温升/冲击和驾驶员评价 |

未来硬件步骤和未确认参数集中在 [commissioning.md](commissioning.md) 与 [hardware-profile.json](hardware-profile.json)。
没有把模拟通过替代实机验收，也没有通过开启宏绕过硬件确认。
