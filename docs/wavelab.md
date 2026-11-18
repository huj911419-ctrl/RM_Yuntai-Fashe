# WaveLab 项目参数工作台

本项目复用电脑上已有的 WaveLab，在原窗口加入“项目参数”页。提供 USB 参数整组读写、冻结记录转换，以及基于假设模型的离线自动搜索。云台和摩擦轮仍使用各自固件、各自会话；拨弹不接入实机。

## 打开

在仓库根目录运行：

```bash
./tools/wavelab/start.sh
```

启动器自动寻找 `~/Documents/Codex/*/*/outputs/embedded-wave-lab`；有多个版本时，用 `--wavelab-root /实际路径/embedded-wave-lab` 指定。也可设置 `WAVELAB_ROOT` 和 `WAVELAB_PYTHON`。优先复用 WaveLab 已有 PySide6、pyqtgraph、pyserial 环境，不安装软件、不覆盖 WaveLab 源码、不读取其历史设备日志。

启动只显示界面，不枚举或连接串口。项目窗口保留 WaveLab 文件分析功能；原通用串口页在这个窗口禁用，避免内部两处同时占用串口。原 WaveLab 仍可单独打开，连接项目设备前应关闭其他串口工具。Linux `exclusive=True` 是协作锁，无法排除不使用该锁的程序。

旧 J4310/MIT 桌面入口属于另一个项目，不是这里的入口。新入口不启动桥接服务或电机。

## 设备参数操作

1. 选择“三摩擦轮”或“双轴云台”，明确选择实际端口。建议使用稳定的 `/dev/serial/by-id/...` 路径。
2. 点击“读取设备参数”。客户端先关闭周期文字输出，再检查正式固件类型、MCU UID、协议版本，并取得带修订号/CRC 的完整快照。
3. 修改“候选值”，可先“保存基线与候选”；下次先读取设备，再“载入候选文件”恢复待审阅的数值。载入会检查机构、字段、单位和范围，不替换当前设备基线，也不写入设备。
4. 通过各机构原有控制途径保持输出停用，点击“停用态提交整组参数”。客户端重新读取基线，若设备、固件、修订或任何数值已改变则拒绝覆盖。
5. 固件收齐全部字段后，由唯一控制任务原子应用。客户端等到 `APPLIED`，再核对完整修订号、CRC 及每个 float32 位模式，才更新界面。

需要包含本次接口的固件，旧固件没有 `param` 命令；这里不负责烧录。参数仅存 RAM，重启恢复编译配置。保存电脑 JSON 不等于 Flash 持久化，也不自动在下次连接时恢复到设备。

当前接口范围：

| 机构 | 可写参数 | 单位与限制 |
| --- | --- | --- |
| 三摩擦轮，13 项 | 公共速度斜坡；F1/F2/F3 各 Kp、Ki、Kd、电流指令限幅 | 斜坡 rpm/s；PID 误差为电机转子 deg/s；电流是 C620 原始指令值。固件再次检查各轮编译时电流上限 |
| 双轴云台，6 项 | Yaw/Pitch 各角度 P、速度 P、速度 I | 依次 1/s、N·m·s/rad、N·m/rad。P>0、I≥0；10000 仅为数值输入上界，不是实机安全搜索范围 |

CAN/ID、方向、传动比、IMU 安装、机械限位、最大输出、硬件确认与使能许可都不在可写表中。未标定配置的零增益可以读出，但不能当作有效整组候选提交。

摩擦轮复用原整组参数邮箱，要求输出停用、没有待执行 RUN 和参数事务；输出停用不代表惯性转速已归零。云台要求新鲜的回中 OFF 输入与停止状态；输出门槛已开放时还检查两电机新鲜健康的 OFF/READY 反馈。修改增益不重建运行状态机、不清故障、不改变安装/输出确认，应用后还需要接收时间晚于本次应用的新 OFF。`gimbal_observe` 始终禁止 CAN TX。

`BENCH_ENABLE_USB=0` 裁掉 USB 通道；`BENCH_ENABLE_PARAMETERS=0` 对两应用关闭本次参数读写能力。`param info` 中 `writable=1` 仅表示能力存在，不表示此刻满足提交条件。

提交超时、断线、重启或读回不符后，界面清除可用基线。COMMIT 不自动重试，重新连接先读当前参数；失去回执不能推断为“肯定没生效”。项目页不发送 RUN、OFF、清故障或重新授权，也不替用户停机。它会发送 `stream off` 让诊断通信安静，结束后不自动恢复周期输出。

## 波形与留证

项目页只列出当前机构本次操作产生的实验文件。切换机构或开始生成新结果时清空旧列表；取消文件选择会保留原列表。清空列表不会删除磁盘上的记录。

“从当前 USB 读取已冻结记录”读取摩擦轮 `scope` 或云台 `record`。只导出已经冻结的窗口，不请求冻结、不启动试验；尚未冻结则报错。已有文本文件也可“导入板端冻结记录”，需要明确声明设备记录或合成记录来源。

转换器保留原文、SHA256、排除原因和分段信息，生成 WaveLab 的 `manifest.json`/`samples.csv`。摩擦轮按三个轮子导出 PID 实验，云台按两个轴导出 motion 实验。它按板端采样时间处理数据，不用 USB 到达时间代替控制周期；记录不全、无效数据、时间间断、修订或目标变化不会被拼成连续实验。云台记录中的 `rate_ref` 是轨迹导数，不冒充内部速度 PI 的目标值。

现有冻结记录不包含完整参数快照和所有辨识所需信号，所以工具不填入猜测的 PID，也不凭这些窗口宣称实机自动调参已经闭环。

CLI 转换示例（输入须为实际已有文件，输出目录必须不存在）：

```bash
python3 tools/wavelab/export_session.py --kind friction --input logs/scope.txt --output build/wavelab-record --recorded
python3 tools/wavelab/export_session.py --kind gimbal --input logs/synthetic-record.txt --output build/wavelab-synthetic --synthetic
```

参数操作和实验结果保存在 `logs/wavelab/时间-机构-操作/`，该目录被 Git 忽略。参数目录包含协议原文、提交前快照、请求值、读回和结果；失败同样留证。这些原始设备日志不随代码提交。

## 自动调参

先构建主机运行器：

```bash
cmake -S tests -B build/host-tests
cmake --build build/host-tests -j8
```

然后点击“运行离线自动调参”。当前执行真实控制算法配合假设电机模型：摩擦轮 PI 默认 9 个候选，单轴云台 P/PI 默认 36 个候选。搜索有数量/范围限制，对误差、超调、触限等设硬约束，再用另一工况复测；不通过则保留合格基线或不推荐。生成的对比实验可直接打开 WaveLab。

仿真结果不会填入设备候选表、不会打开串口、不会修改固件默认参数。WaveLab 原“AI 调参”页主要是生成分析资料包，不能当作已经具备实机自动试验能力。

完整参数分类、搜索计划格式和后续实机闭环路线见 [自动调参设计](wavelab-autotune.md)。目标是完成一次实物确认后，让可辨识、可搜索的参数按阶段自动试验；不是让所有常量一起盲搜。

## 代码入口与协议

| 文件 | 职责 |
| --- | --- |
| `tools/wavelab/launch.py`、`panel.py` | 复用已有 WaveLab 窗口；项目页、后台任务、结果保存 |
| `tools/wavelab/parameters.py` | 设备身份、float32/CRC、整组事务与读回；可注入假设备测试 |
| `module/parameter_link/` | 无 HAL/RTOS 的通用有界参数协议 |
| `application/friction_bench/friction_parameters.c` | 映射到已有摩擦轮整组参数邮箱 |
| `application/gimbal_dual/gimbal_parameters.c`、`gimbal.c` | USB 适配、六增益邮箱，由 GimbalTask 消费 |
| `tools/wavelab/export_session.py` | 原始冻结文本到 WaveLab 实验文件 |
| `tools/wavelab/autotune.py`、`tests/wavelab/tuning_runner.c` | 有界搜索、独立复测与真实算法仿真执行器 |

USB ASCII 协议以 LF 分行；数值以 8 位十六进制 IEEE754 binary32 位模式传输，CRC32 只覆盖有序 float32 小端字节，不包含头部。这与旧 `friction_profiles.py` 的 FRP1 文件 CRC 不同，不能直接混用。

```text
param info
param read
param begin <token_u32> <baseline_revision_u32> <crc32_hex8>
param field <token_u32> <index> <float32_hex8>
param commit <token_u32>
param state <token_u32>
param abort <token_u32>
```

`read` 的 SNAP/VALUE/END 来自一个冻结副本；提交经过 STAGING → QUEUED → APPLIED/FAILED。暂存有固定 30 秒总期限，查询不续期；会话改变取消尚未提交的暂存。ABORT 不能撤销已经排队的提交。固件在 BEGIN、COMMIT、任务实际消费时检查各自约束，PC 不把 QUEUED 当成成功。

协议面向单个本地调试客户端，不提供安全认证或跨重启的可靠投递。已有 USB 文本单项调参入口继续兼容；其他入口修改参数会增加修订，WaveLab 必须重新读取。
