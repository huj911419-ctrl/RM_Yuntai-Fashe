# 2026-10-22 项目维护与回归记录

本轮修复项目整洁度检查发现的测试遗漏、报告误导、过时操作说明和编译告警。控制参数、硬件标定、输出许可和应用总线所有权保持原值；云台与摩擦轮继续独立构建。

## 修改

- 把 attitude、bmi088_sensor、imu_port 和三种固定种子的 control_stress 接回 CMake/CTest。
- CMake 检查没有构建目标的 C 测试源；通过临时添加一个未注册测试源，验证配置会失败，并已移除该临时文件。该检查约束源码挂接，目标的 CTest 命令仍需显式注册。
- 离线报告从 CTest 标准输出读取实际压力种子；测试名、固定文案或跳过结果不再当作执行证据。增加报告回归测试。
- 移除未调用的 DJI 离线日志回调及已注释的注册块；当前离线保护继续由控制任务按反馈时间戳检查。移除无使用者的旧 BENCH_ENABLE_COMMAND_AUTHORITY 开关。
- 更新双轴开关、CAN 被动观察、IMU 安装计划、USB 事件与任务周期说明；旧研究标为历史，修正或注明缺失的 9 处本地链接。
- 保留通用驱动、旧 Git 历史、已有离线性能证据和用户 pelican_bike.html；未清空历史 build 目录。

## 执行结果

主机全新配置/编译及 CTest **102/102 通过**：原有 95 项 + 恢复的 6 项 + 报告检查 1 项。
压力种子 1、20260929、4294967295 均由实际执行输出确认；每个种子包含 100000 控制步、10000 VOFA 轮询和 500000 DBUS 字节。
本轮检查非厂商 Markdown 的内联本地文件链接，缺失目标为 0；没有验证网络地址或所有标题锚点。`git diff --check` 通过。

| ARM 配置 | text / data / bss（字节） | 本轮告警 |
| --- | --- | --- |
| gimbal_observe | 114132 / 352 / 58808 | 0 |
| gimbal_controlled | 114700 / 352 / 58808 | 0 |
| friction_bench | 133652 / 1512 / 52032 | 0 |
| observe_all_off | 79308 / 100 / 40384 | 0 |
| observe_remote_only | 103780 / 352 / 58424 | 0 |
| observe_raw_imu | 114164 / 352 / 58808 | 0 |
| observe_vision_off | 114052 / 352 / 58808 | 0 |
| controlled_pitch_off | 114732 / 352 / 58808 | 0 |

三种正式固件及五种隔离组合均编译成功。云台反汇编检查实际 ControlTask → GimbalTask → DualRuntimeStep → DualGimbalStep 调用；观察版 ELF 无 CAN 发送函数。
使用项目增量固件构建入口；上表告警为本轮编译日志统计。主机验证使用全新临时构建。

首次尝试收紧主机 -Werror 时，功能裁剪测试中未调用的辅助函数和日志桩丢弃的参数触发错误；保留原有局部 unused 豁免后完整重跑通过，其余警告仍按错误处理。失败记录保留，本轮创建的失败临时构建已安全清理。

## 复现

在仓库根目录运行：

```bash
python3 tests/verify_offline.py --jobs 8 --output build/cleanup-20261022/host
python3 tools/gimbal/verify_firmware.py --gcc-path /home/hjj/.local/share/stm32cube/bundles/gnu-tools-for-stm32/14.3.1+st.2/bin --jobs 8 --output build/cleanup-20261022/arm
git diff --check
```

其他电脑替换 --gcc-path 为本机 GNU Arm 工具目录。正式产物仍在 build/gimbal_observe、build/gimbal_controlled、build/friction_bench，隔离变体在 build/isolated。
完整机器可读证据见 [maintenance-20261022.json](maintenance-20261022.json)，包含测试状态、压力种子、源码摘要、构建命令和固件 SHA-256。原始本地日志保存在 build/cleanup-20261022，未作为源码提交。

## 完成层级

- 本轮软件维护完成；完整离线回归通过；STM32 ARM 构建通过。
- 没有烧录、连接串口/调试器或向实机发送命令。
- 实物标定、IMU 安装轴确认、CAN/SPI/UART 实际时序、机械限位和比赛控制性能仍待硬件验证。
- 本轮没有调整 PID 或仿真参数，不能把测试入口补齐描述为实机控制性能提升。
