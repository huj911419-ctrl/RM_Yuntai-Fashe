# 摩擦轮 USB 原始日志分析

直接读取已保存的 UTF-8 文本，不访问串口、不发送命令、不自动调 PID。格式来自正式 `application/friction_bench/friction_usb_log.c`；测试先执行该生产格式化代码得到真实格式，再注入缺失和异常数据。

```bash
python3 tools/friction/analyze_log.py logs/friction.txt \
  --output build/friction-analysis.json --markdown build/friction-analysis.md
```

输出必须是新文件；不覆盖原始记录。退出码 0 表示存在可分析帧且未检测到格式/时序问题，**不是电机验收通过**；退出码 2 表示数据不足或发现问题，仍保存可用段和问题所在行。操作系统/路径错误会报错，不伪造空报告。

需要完整 `FRMETA ... FRMETA_END`、FRSCHEMA、三轮 FRPID 及 `FS/FM/FT/三条FW/FE`。当前只接受 schema=1、已知单位和 speed_pid_conditional_v1 策略。普通中文 status、FAS 摘要、截图不能替代原始帧。串口软件在每行前附加电脑时间会破坏协议前缀，采集时请保存原始文本。

工具检查版本、重复键、完整标记、字段数、整数范围、序号、时间、使能掩码及固定点误差的一致性；数值裁剪或非有限数据不参与计算。去除过期/无效反馈、故障、重新授权等待、超时和未使能轮。电流输出保持 C620 raw 单位；转速均为电机转子 RPM。

按 USB 会话、配置/修订、控制来源及来源代数、目标、使能、故障和采样周期分段。缺帧或间隔超过目标周期的 1.5 倍、板端丢行/跳帧计数变化均切断连续观测；不插值补出“理想波形”。正常 uint32 回绕支持。复位与时间反序不能猜测为普通回绕；建议每次板卡重启单独保存文件，尤其 USB session 重新从 1 开始时。

每轮输出：

- 合格/被排除样本数及原因；
- 相对参考的跟踪 RMSE、峰值绝对误差、触限样本比例、输出峰值；
- 稳态段的误差均值/RMSE/峰值、实际转速均值/样本标准差、误差带内比例；
- 温度范围、观测间隔、控制任务累计异常计数；
- 从本段参考首次到位至进入误差带的**观测稳定时间**，仅连续合格数据且满足至少 200 ms 或配置中更长的驻留条件才输出，否则 null。

稳定时间不是从真实命令到执行的响应时间；20 ms 降采样也不能证明高速掉速峰值、瞬态超调或精确触限持续时间。报告不自动判断比赛弹速/散布合格，不给没有数据依据的 PID 值。

复现示例全部来自主机夹具：

```bash
cmake -S tests -B build/host-tests
cmake --build build/host-tests -j8
ctest --test-dir build/host-tests -R friction_log_analyzer --output-on-failure
python3 tools/offline/measurement_report.py --output build/measurement-example
```

2026-10-23 补充：板端短时毫秒级**任务快照**及独立 scope 导出已实现，见 [记录器说明](../../docs/friction-scope.md)。它不是 IRQ 级原始 CAN 采样，不取代长时间 log 2。自动升速执行器、滤波前原始高速记录与实物光电捕获适配仍未实现。

## 离线试验与模型拟合

`python3 tools/friction/run_virtual_trials.py --output build/my-virtual-trials` 运行正式控制代码的假设三轮模型，输出性能/故障报告和合成拟合数据；没有串口或电机 IO。`identify_model.py` 校验独立文件的时间/单位/激励，拟合动力学比值但不改参数。硬件元数据示例确认位默认 false。流程、指标和未验证范围见 [试验说明](../../docs/friction-trials.md)。

## 换轮/换电调蓝牙半自动标定 (`wheel_tuner.py`)

默认通过 `JDY-31-SPP` 蓝牙（`20:26:41:ED:CC:57` Ch1）连接，也支持 `--port /dev/ttyACM0` 走 USB CDC；仅用空载受控激励标定速度环 `Kp/Ki`，并将每套摩擦轮/电调保存为 `tools/friction/profiles/<name>.json` 档案：

```bash
# 查看已保存档案
python3 tools/friction/wheel_tuner.py profiles list

# 仅体检指定轮（在线/温度/CAN，加 --spin-check 做 600 RPM 方向检测）
python3 tools/friction/wheel_tuner.py check --wheels 1,2 --spin-check

# 对换过的轮子执行 4 阶段标定并保存档案（方向检查 -> 惯量辨识 -> Kp/Ki 寻优与 5000 RPM 复测 -> 多轮一致性验证）
python3 tools/friction/wheel_tuner.py tune --wheels 1,2 --profile new_wheels --write-config

# 若同时需要直接编译并无线烧录：加上 --flash；后续换回旧轮可直接应用档案
python3 tools/friction/wheel_tuner.py apply --profile default_20261128 --to-board --write-config
```
