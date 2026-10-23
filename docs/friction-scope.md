# 摩擦轮短时任务记录与 USB 导出

本功能已进入正式 `friction_bench` 的 `FrictionTask → PublishTelemetry → FrictionRecorderPush` 调用链。云台仍使用自己独立的 record 协议；没有合并任务、CAN 所有权或控制授权。

## 保存哪些数据

固定 256 条记录，正常每个不同的板端毫秒最多一条；新的故障边沿即使同毫秒也保留。每轮记录目标/参考/滤波反馈 RPM、P/I/D 和输出 raw、反馈电流 raw、温度、反馈的 last_rx_ms，以及反馈有效/有限数/时间戳变化/输出触限标志。样本还保存请求/使能/在线/就绪掩码、阶段、故障、任务步长、命令年龄、参数修订和本控制周期消费的命令来源/代数。

这些是**控制任务快照**，不是每一帧 CAN 的原始采样。当前 DJI 驱动的速度/电流已经滤波；反馈来自本周期读取，输出来自随后控制计算，期间 IRQ 可能更新驱动反馈。不能把它们当作同一瞬间的原始传感器采样对。

RX_CHANGED 只表示反馈毫秒时间戳不同；多帧可能同毫秒到达，也可能两次任务采样之间已经收到多帧。连续记录相同反馈不算新的 CAN 帧。要证明真实 CAN 频率或分析滤波前的极速变化，仍须后续增加 IRQ 级原始采样。

默认缓冲总占用 **39,992 字节**；满后覆盖最老数据。正常 1 ms 周期时约保留 256 ms 窗口；不能把它当作整段试验长日志。`BENCH_ENABLE_USB=0` 或摩擦轮全部关闭时不分配这个缓冲，也不采样。

## 冻结与控制隔离

- 启动期间先记录；首次控制无故障、初始化成功且所有编译启用的轮都有在线反馈后，才开启自动故障触发，避免上电等待反馈就耗尽窗口。
- 首个新运行故障触发，之后再保存 **64 条**记录并冻结。CONFIG 不触发自动冻结，配置错误仍可由手动诊断冻结保留。
- `scope freeze` 仅排队“冻结诊断记录”；唯一控制任务消费该请求。它不使能、不停机、不续租、不修改 PID，也不清故障。
- **冻结不会停止电机。**控制器及原有命令超时继续运行；诊断工具不能替代机构自己的停机流程。
- 冻结一旦完成，本次启动内不再复位/重新武装记录器。没有 scope reset/clear/run；重复 FrictionInit 也不能擦掉记录。想继续长期观察请用普通 log 2；重新启动固件后的所有控制授权仍由原有安全流程决定。
- 查询只复制一条记录，格式化在低优先级 USB 任务内；控制循环不 printf、不等 USB、不分配堆。

## 使用方法（取得硬件后）

先保持云台与摩擦轮独立，确认当前是摩擦轮固件。原串口助手的诊断命令：

```text
stream off
scope
scope freeze
scope
scope 1
```

最后一行的起始序号必须采用 scope 返回的 first；它不一定是 1。每页最多 2 条样本，每条样本包含一个头、一个状态行和三条轮数据。冻结请求返回 accepted/pending 不等于已经完成，必须看到 frozen=1、pending=0。

默认电脑导出只接受已经自动/手动冻结的窗口：

```bash
python3 tools/friction/capture_scope.py \
  --port /dev/serial/by-id/实际设备名 --output logs/friction-scope-001
```

若要明确请求冻结当前窗口，加 `--freeze`。工具先核对 profile=friction_bench，才发送诊断请求；不会自动选串口、重连、重放或发送任何电机运行/停机/调参命令。没有硬件时不要运行串口命令；本次开发仅注入假串口测试。

输出：

- capture.txt：完整协议往返和错误现场；
- scope.txt：冻结后的完整分页文本；
- samples.csv：每轮每条样本、单位转换和有效性标志，包含无效行供排障；
- report.json：窗口完整性、时间间隔、反馈时间戳变化、合格样本误差、触限比例和故障。

对已保存文本可再次离线分析：

```bash
python3 tools/friction/scope.py logs/friction-scope-001/scope.txt \
  --output build/scope-report.json --csv build/scope-samples.csv
```

现有只读终端也允许摩擦轮 profile 的 scope 查询和显式诊断冻结；云台 profile 拒绝它们。不要让多个客户端同时占串口。

## 线协议及分析边界

schema=1：scope 为区间与冻结状态，scope_units 为缩放/超时，fscope 为样本头，fscope_state 为消费时状态，fscope_w 为三轮数据，scope_end 为完整性标记。scope_missing、complete=0、页不全、重号、漏号、时间倒退或中途元数据变化都使完整导出失败，保留原始文本，不能默默补样。

RPM 线值除以 1000；P/I/D、输出及反馈电流保持 raw 整数（导出时取整），不能解释为电源安培。前三者及输出按逻辑方向归一；反馈电流保留物理反馈方向。flags 位：1 收到过反馈、2 数值有限、4 反馈毫秒时间戳变化、8 触限、16 可完整表示为导出整数。分析还检查反馈年龄、使能/请求/在线、命令年龄、任务步长和故障；有限值不等于新鲜或健康。

报告的总体 RMSE 是本窗口相对参考的合格样本误差，可能含不同目标或修订；原始 revision/source/target 全部保留，比较参数时必须取相同工况。触限是样本比例，不是精确持续时长。1 ms 时间戳精度不能证明真实周期抖动小于 1 ms，也不证明实测弹速/散布合格。

主机测试包含真实 FrictionTask、真实生产 USB 格式、模拟 CAN 和假串口。ARM 静态栈帧：MotorTask 16 B、FrictionTask 176 B、PublishTelemetry 472 B、FrictionRecorderPush 184 B，四者合计 848 B；这不包含所有库调用、异常/FPU 上下文或实际高水位。BenchService 当前栈为 512 words。实板仍须测任务时间、关中断时间、USB 吞吐、栈高水位和反馈到达率。
