# 继续开发交付：测量、出弹观察和摩擦轮分析

日期：2026-10-23。代码提交：`44a2c06`。完整摘要、源码/二进制哈希、构建命令和产物信息见 [JSON 证据](measurements-20261023.json)。

## 本轮已实现

| 内容 | 代码和接口 | 运行范围 |
| --- | --- | --- |
| 摩擦轮原始 USB 文本分析 | [工具](../../tools/friction/README.md)；校验、分段、误差、触限样本比例、温度、观测稳定时间、JSON/Markdown 报告 | PC 离线文件 |
| 双光电门测速核心 | [接口契约](../feeder/shot-observation.md)；去抖、顺序/漏门/重叠检查、回绕、输入丢失、原始时间与版本 | 纯 C 主机测试；ARM 独立对象 |
| 单索引与出弹观察关联 | 同一事务的机械完成 + 光电通过；超时/回放/错版本锁定；新 OFF 重授权；未确认不退款 | 独立离线测试 |
| 复现实验与架构保护 | measurement_report.py、verify_portable_arm.py、CTest 注册、正式镜像符号排除检查 | 不连接设备、不烧录 |

两个新模块没有接入实际控制任务或占用总线。云台、摩擦轮继续独立；三个正式固件的运行和安全门槛未修改。

## 实际执行结果

| 验证 | 结果 |
| --- | --- |
| 完整新构建主机回归 | **115 / 115 CTest 通过** |
| 摩擦轮分析器内部测试 | **13 个 Python 测试方法通过**；使用真实生产格式化代码输出 |
| ASan + UBSan | **4 / 4**：测速、关联、拨弹观察联测、分析器及其 C 格式化夹具 |
| 正式 ARM 构建/调用链/隔离检查 | **8 / 8**（三种正式应用及五种开关组合，增量检查） |
| 独立 Cortex-M7 hard-float 对象 | **4 / 4**：feeder_control、fire_permission、shot_measurement、shot_tracker |
| 实物或比赛验证 | **未进行** |

正式镜像 text/data/bss（字节）：观察云台 116516/352/79336，待标定云台 117060/352/79336，摩擦轮 133652/1512/52032，与本轮前一致。构建器确认新观察模块不在这些镜像中；观察云台仍无 CAN TX 函数调用。

量化结果全部来自合成输入：

- 358 个时间间隔的确定性扫描（含 uint32 回绕）：相对双精度公式的最大浮点差 **7.50165219e-06 m/s**。这是数值精度，不是光电测速精度。
- 假设距离 **0.2 m**、合成通过时间 **12,500 us** → **16.000000 m/s**。它既不是推荐弹速，也不是实测值或比赛规则。
- 6 s 虚拟拨弹联测：**3 次 SINGLE、3 次机械索引完成、3 对光电沿、3 个关联通过**，故障计数为 0。光电沿由测试注入，未模拟弹道或真实传感器。
- 生产摩擦轮日志夹具：三轮目标均 1,000 RPM、输入反馈均 999.125 RPM；分析器给出各轮 **RMSE 0.875 RPM**。仅一帧，稳定时间为 null，不能用来评价真实控制器。
- 另一个 27 帧合成瞬态测试确认观测稳定时间 **80 ms**、帧间隔 **20 ms**；只用于校验报告公式和连续观测条件，不是电机响应数据。

故障测试覆盖：漏门、第二门先到、重复沿、重叠、输入丢失、时间反序、未来/旧时间、回绕边界、序号耗尽/漏号/回放、错误时钟/标定、忙时事务及 OFF 恢复。恢复数据不自动重新预留；无效结果不进入测速指标。摩擦轮缺行、坏数值、过期反馈、重复/反序帧、配置变化和来源切换均有回归。

## 复现

所有输出目录/报告文件使用新名称，避免覆盖原始证据：

```bash
python3 tests/verify_offline.py --jobs 8 --output build/measurement-regression
cmake -S tests -B build/host-tests
cmake --build build/host-tests -j8
python3 tools/offline/measurement_report.py --output build/measurement-run
python3 tools/gimbal/verify_firmware.py --jobs 8 --output build/measurement-firmware
python3 tools/offline/verify_portable_arm.py --output build/measurement-arm-objects
```

对用户以后保存的摩擦轮文本：

```bash
python3 tools/friction/analyze_log.py logs/friction.txt \
  --output build/friction-report.json --markdown build/friction-report.md
```

Sanitizer 重跑：

```bash
cmake -S tests -B build/measurement-sanitized \
  -DCMAKE_C_FLAGS='-fsanitize=address,undefined -fno-omit-frame-pointer -fno-pie' \
  -DCMAKE_EXE_LINKER_FLAGS='-fsanitize=address,undefined -no-pie'
cmake --build build/measurement-sanitized \
  --target shot_measurement shot_tracker shot_observation_contract friction_usb_log -j8
ctest --test-dir build/measurement-sanitized \
  -R '^(shot_measurement|shot_tracker|shot_observation_contract|friction_log_analyzer)$' --output-on-failure
```

本地原始证据位于 `build/offline-measurements-20261023/`，不提交编译产物和原始日志；版本化 JSON 保留必要摘要与哈希。

## 边界与剩余工作

本轮软件和离线检查已完成；**没有宣称整个 RoboMaster 项目或所有后续软件已经完成**。

自动实机试验执行器、摩擦轮板端毫秒级记录、波形/模型拟合、裁判原始协议和预算预留所有权尚未实现。实际光电捕获 BSP、时钟/引脚、电平、传感器选型/误差、迟到弹丸的排空时间、M3508 电调和传动标定均未确认。实机统一入口与机构联合仍按用户要求留到各机构独立验证之后。

已更新 AGENTS.md 与 development-status.md。GitHub 推送本轮尝试失败：本机未提供 Git HTTPS 登录凭据。本地提交保留，未强推、未改远端历史。`pelican_bike.html` 未修改、未加入提交。
