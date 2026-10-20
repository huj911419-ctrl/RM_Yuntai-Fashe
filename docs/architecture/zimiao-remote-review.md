# zimiao 遥控云台对照与适配

2026-10-16，按用户要求只查看遥控云台相关实现，将适用部分写入当前项目；本轮没有烧录。
参考仓库：[huj911419-ctrl/zimiao](https://github.com/huj911419-ctrl/zimiao)，
固定提交 `a8e46aa215ac2153ab15afeda9adff5a97a51d2c`。

## 源码依据

- [application/cmd/dt7_cmd.c](https://github.com/huj911419-ctrl/zimiao/blob/a8e46aa215ac2153ab15afeda9adff5a97a51d2c/application/cmd/dt7_cmd.c)：
  CH0/CH1、左右拨杆、死区、双通道回中、手动速度请求。
- [module/remote/remote_control.c](https://github.com/huj911419-ctrl/zimiao/blob/a8e46aa215ac2153ab15afeda9adff5a97a51d2c/module/remote/remote_control.c)：
  DBUS 字段、完整帧验证、短包不续期及 100 ms 有效期。
- [application/gimbal/dual_hold_bringup.md](https://github.com/huj911419-ctrl/zimiao/blob/a8e46aa215ac2153ab15afeda9adff5a97a51d2c/application/gimbal/dual_hold_bringup.md)：
  当前左右拨杆操作、回中保持、双轴及验证范围。仓库早期说明与当前选轴映射存在差异，本次以源码及此页为准。
- [application/gimbal/gimbal_manual_config.h](https://github.com/huj911419-ctrl/zimiao/blob/a8e46aa215ac2153ab15afeda9adff5a97a51d2c/application/gimbal/gimbal_manual_config.h)：
  GM6020 输出与角度/速度环参数、IMU 坐标、通道方向。

## 已写入的行为

| 项目 | 当前适配 |
| --- | --- |
| 右摇杆水平 CH0 | Yaw 电机侧 rad/s 请求，保留当前方向配置 |
| 右摇杆垂直 CH1 | 参与 OFF 和进入 MANUAL 的回中判断；未生成 Pitch 输出 |
| 左拨杆 S1 | 上=Yaw，中=Pitch，下=双轴；双轴请求只执行本机已组合的 Yaw |
| 右拨杆 S2 | 下=OFF，上=MANUAL，中=HOLD；HOLD 当前未支持，撤销请求并停机 |
| 死区 | 原始偏移 ±80，满量程 ±660；死区外线性映射剩余行程 |
| 启动与恢复 | 回中 OFF 后再回中进入 MANUAL；偏杆启用、切轴、失联/非法输入、HOLD 后都需重新回中 OFF |
| 运行时 CH1 | 不影响 Yaw 速度；仅在解锁过程中检查回中 |
| 短包 | 保留仍新鲜的旧有效帧，不解码、不延长有效期；超过 100 ms 停机 |
| 只读诊断 | 新增 `[RC_request]`：模式、选轴、回中、需 OFF、模式支持状态和快照新鲜度 |

S1/S2 线值上=1、中=3、下=2，不能按数值大小推断档位顺序。
实际操作见 [云台说明](../../application/gimbal_bench/README.md#操作与状态)。

输入翻译和输入解锁留在 `application/robot_cmd/gimbal_remote`，仅输出 `GimbalCommand_s`。
`application/gimbal_control` 不依赖 DBUS，仍消费电机侧 rad/s，并独立检查时效、执行器健康与使能顺序。
命令原始接收时间、队列内停机保留、单任务所有者和可关闭的来源仲裁均保留。
接收侧会额外检查有效帧间隔，避免同一次排空中较新的 MANUAL 覆盖已经超时的许可。
关闭来源仲裁后，同样必须通过输入回中规则和执行器保护。

## 电机及尚未组合的部分

参考工程是 GM6020 双轴角度 P + 速度 PI，手动回中后仍维持角度。
本机为 DM-J4310 单 Yaw，CAN1 / ESC_ID=0x000 / CTRL_MODE=3；驱动器内闭合速度环。
本次继续使用满杆 1 rad/s、加速度 2 rad/s²、已有模式握手、反馈确认及故障锁存。
GM6020 的 CAN 输出单位、速度 PI 增益、满杆 240°/s 和 INS 坐标方向没有复制到 DM 电机。

因此当前 MANUAL 松杆是减速到零；HOLD 中档停用输出，**都不提供角度保持或 IMU 稳定控制**。
IMU 安装轴向尚未确认，参考工程的 IMU 坐标与符号不能直接视作本机电机方向。
角度保持仍需先确认坐标、正方向、零点参考、传动关系和有效反馈，再将已有 `module/yaw_angle` 核心
组合到速度接口；Pitch 还需独立的电机、反馈和机械限位配置。
自动瞄准、键鼠、底盘、摩擦轮与旧业务入口均未纳入本次移植。

## 验证

- CMake 主机测试 68 项通过，包含架构依赖检查。
- `gimbal_commands` 覆盖死区边界及正反向、两通道回中、模式/选轴拒绝、同批停止、短包/原始时间、
  接收间隙超时、时间回绕和配置合法性。
- `gimbal_application` 使用真实任务、输入、仲裁和 DM 协议链，仅替换外部传输；验证停机、重新解锁和故障锁存。
  `switch_authority_off` 同样执行整条应用链；遥控单开、电机单开和全关的主机配置也通过。
- USB 诊断测试验证 HOLD 标识、快照过期、查询不改输入时间/解锁状态以及整份报告容量。
- GNU Arm 14.3.1 编译通过：默认云台、遥控单开、电机单开、模块全关、来源仲裁关闭，共 5 种配置。
  默认产物在 `build/gimbal_bench/`，隔离验证产物在 `build/zimiao-check/`；这些构建未出现编译警告。

主机测试不模拟云台机械负载，本轮没有硬件运动验证，也没有调用烧录器。
