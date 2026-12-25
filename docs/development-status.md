# 离线开发进度与长期约定

最近更新于 2026-12-25。

- **双轴云台（模式二 `gimbal_dual`）在可选直接手动武装（`GIMBAL_DIRECT_MANUAL_ARM=1`，仓库默认仍为 `0` 且 `GIMBAL_ENABLE_MOTOR_OUTPUT=0`）中同时忽略 `S1` 与 `S2`，并定位当前未动作根因为 `UART5`（`PD2`）无 DBUS 字节流入。**
  - **代码改动（默认关闭）**：
    - `application/robot_cmd/dual_remote.{h,c}`：`direct_manual_control=true` 时忽略 `S1` 与 `S2`（双轴同时受控，在线即 `DUAL_GIMBAL_MANUAL`，不再因 `S2=DOWN` 置 `stop_pending`）；默认 `false` 行为不变。武装后遥控超时（`>100 ms`）或任意硬件故障仍立即双轴失能并锁存 `needs_off=true`。
  - **离线验证**：严格 C11+ASan/UBSan 通过 `test_direct_manual_arm`（含 `S2=2/3/1` 均解锁与运动、遥控超时锁存、运行期故障锁存）、`test_inputs`、`test_yaw_c2_integration`；`check_architecture.py`（110 文件）、`verify_portable_arm.py`（9 Cortex-M7 对象）及默认关输出 `make -f Makefile.gimbal -j`（`text=144508, data=348, bss=91888`）全部通过。
  - **实板台架验证**（`BENCH_DEFINES="-DGIMBAL_ENABLE_MOTOR_OUTPUT=1 -DGIMBAL_YAW_HT_PROTOCOL_CONFIRMED=1 -DGIMBAL_YAW_HT_ENCODER_CONFIRMED=1 -DGIMBAL_DIRECT_MANUAL_ARM=1"`，`text=144556, data=348, bss=91888`，双扇区烧录校验 `144,908 B OK`；原始记录见 `gimbal_dual_ignore_s2_live_20261225.log`）：
    - Pitch `DM4310 (0x04/0x54)`：`DM_MIT_READY`, `fault=0`, `mechanical_rad=-0.701`, `temp=23/23°C`, `on=false`。
    - Yaw `HT5036 (id=1)`：`HT_DRIVE_READY`, `fault=0`, `mode=1`, `fault_code=0`, `pos_raw=2770`, `vel_raw=0`。
    - `CAN2 CLASSIC_1M`：`sent=775, rejected=0, can_received=724, ht_sent=750, ht_rejected=0, ht_can_received=750, aborted=0, overflow=0, fault_history=0`，`ECR=0xd0000`（`TEC=0, REC=0, CEL=13`）。
    - BMI088：`valid_for_control=true, calibration_count=1000, roll=-0.02506 rad (-1.44°), pitch=-0.57617 rad (-33.01°)`。
    - **DT7 诊断**：`UART5` 配置与 `6e7aa4c`（曾收 418 帧）完全一致（`PD2 AF8_UART5`, `CR1=0x152d`, `BRR=0x4b0`, `ISR=0x6000d0`, `RxState=0x22`, `ErrorCode=0`, `NVIC UART5_IRQn` 使能，`POWER_5V=1`），但刷前 245 s 与刷后 6 s 均观测到 **`remote_bytes=0, dbus.sequence=0, dbus.valid=false`**（`motors_confirmed_off=true, boot_armed_once=false, arm_dwell_ms=0, control.fault=14`），须排查 DT7 发射机供电/对频、DR16 指示灯及 `UART5` 三芯 DBUS 排线。

- **双轴云台（模式二 `gimbal_dual`）新增可选直接手动武装（`GIMBAL_DIRECT_MANUAL_ARM`，仓库默认仍为 `0` 且 `GIMBAL_ENABLE_MOTOR_OUTPUT=0`）并完成台架实板验证（Case B：硬件全绿待 DT7 上电自动解锁）。**
  - **原因**：原 `manual_only` 下将 `S2` 从 `DOWN` 拨到 `UP` 会经过 `MIDDLE` 档，触发 `DUAL_FAULT_REMOTE (2)` 并重新锁存 `needs_off=true`；临时试验 `AutoRetransmission=ENABLE` 还会让启动未 ACK 帧滞留 `TXBRP` 超过 2 ms 触发 `TX` 故障（`DM_DRIVE_TX=0x10`, `HT_FAULT_TX=0x40`, `rejected=12, aborted=12`），已将 `bsp/dual_gimbal_port/dual_gimbal_port.c` 恢复为 `AutoRetransmission = DISABLE`。
  - **代码改动（默认关闭）**：
    - `application/robot_cmd/dual_remote.{h,c}`：新增 `direct_manual_control`（默认 `false`）；开启后忽略 `S1`（双轴同时受控），`S2=UP/MIDDLE` 均为 `DUAL_GIMBAL_MANUAL`，`S2=DOWN` 为 `DUAL_GIMBAL_OFF`（`stop_pending=true`），不再因经过 `MIDDLE` 档锁存遥控故障。
    - `application/gimbal_control/dual_gimbal.{h,c}`：新增 `auto_arm_centered_manual`（默认 `false`）、`arm_dwell_ms` 与 `boot_armed_once`；仅在首次启动时，`fault == 0`、双电机就绪、IMU 有效、DT7 处于回中 `MANUAL` 稳定保持 `300 ms` 后自动解除启动锁存；武装后的运行期故障仍强制锁存 `needs_off=true` 并要求 `S2=DOWN` 复位。
    - `application/gimbal_dual/{gimbal_dual_config.h,hardware_config.c}`：新增 `#ifndef GIMBAL_DIRECT_MANUAL_ARM`（默认 `0`），联动上述两项开关。
  - **离线验证**：`check_architecture.py`（110 文件）、`verify_portable_arm.py`（9 Cortex-M7 对象）、严格 C11+ASan/UBSan 的 `test_yaw_c2_integration`、`test_inputs` 与 `test_direct_manual_arm`，以及默认关输出 `make -f Makefile.gimbal -j`（`text=144532, data=348, bss=91888`）全部通过。
  - **实板台架验证（`BENCH_DEFINES="-DGIMBAL_ENABLE_MOTOR_OUTPUT=1 -DGIMBAL_YAW_HT_PROTOCOL_CONFIRMED=1 -DGIMBAL_YAW_HT_ENCODER_CONFIRMED=1 -DGIMBAL_DIRECT_MANUAL_ARM=1"`，`text=144580, data=348, bss=91888`，双扇区烧录校验 `144,932 B OK`）**：
    - 启动 6 s 后经只读 SWD+GDB 采集（`gimbal_dual_live_running_20261225.log`）：
      - Pitch `DM4310 (0x04/0x54)`：`DM_MIT_READY`, `fault=0`, `mechanical_rad=-0.701`, `raw=-0.375`, `on=false`, `temp=23/22°C`, `state=0`。
      - Yaw `HT5036 (id=1)`：`HT_DRIVE_READY`, `fault=0`, `mode=1`, `fault_code=0`, `pos_raw=2773`, `vel_raw=0`, `torque_raw=0`。
      - `CAN2 CLASSIC_1M`：`sent=778, rejected=0, can_received=727, ht_sent=753, ht_rejected=0, ht_can_received=753, aborted=0, overflow=0, fault_history=0`，`ECR=0xd0000`（`TEC=0, REC=0, CEL=13`）。
      - BMI088：`valid_for_control=true, calibration_count=1000, roll=-0.02615 rad (-1.50°), pitch=-0.57841 rad (-33.14°)`。
      - DT7（`UART5`）：`dbus.valid=false, sequence=0`（遥控器当时未开机）；因此处于 Case B（`motors_confirmed_off=true, boot_armed_once=false, control.fault=14 [REMOTE|IMU|MOTOR]`，等待 DT7 开机回中 `MANUAL` 保持 `300 ms` 自动解锁；实机带遥控联动待用户开机验证）。

- **双轴云台（模式二 `gimbal_dual`）完成 DT7 实板联调、三项联调前修复及全绿上电握手验证（仓库默认构建仍保持 `GIMBAL_ENABLE_MOTOR_OUTPUT=0`）。**
  - **代码修复**：
    - `bsp/dual_gimbal_port/dual_gimbal_port.c`：`DualPortSendHt()` 急停仅在 TX FIFO 无空位时才中止 `TXBRP`，避免取消 2 µs 前刚入队的 Pitch `DM4310 0xFD` 失能帧。
    - `application/gimbal_dual/gimbal_dual_config.h`：将 `GIMBAL_YAW_HT_PROTOCOL_CONFIRMED` / `GIMBAL_YAW_HT_ENCODER_CONFIRMED` 改为 `#ifndef` 包裹（默认仍为 `0`），并将 `GIMBAL_PITCH_MIN_RAD` 默认从 `-0.66f` 调至 `-0.76f`（匹配实测静止下限 `-0.694..-0.701 rad`，对应软下限 `-0.71f` / 硬故障 `-0.76f`）。
    - `application/gimbal_dual/hardware_config.c`：DT7 右摇杆映射调为 `.direction = {-1, 1}`（左推 `+yaw` 逆时针左转 / 右推右转，上推 `+pitch` 抬头 / 下推低头，与固件一一致），初始限速 `.max_rate_rad_s = {0.8f, 0.8f}`；两轴 `setup_timeout_ms` 放宽至 `3000U`。
  - **离线验证（默认关输出）**：`check_architecture.py`（110 文件）、`verify_portable_arm.py`（9 Cortex-M7 对象）、严格 C11+ASan/UBSan `test_yaw_c2_integration` 及默认 `make -f Makefile.gimbal -j`（`text=144316, data=348, bss=91880`）全部通过。
  - **实板台架使能版预解锁验证**（以 `BENCH_DEFINES="-DGIMBAL_ENABLE_MOTOR_OUTPUT=1 -DGIMBAL_YAW_HT_PROTOCOL_CONFIRMED=1 -DGIMBAL_YAW_HT_ENCODER_CONFIRMED=1"` 编译，`set WORKAREASIZE 0` 置于 `stm32h7x.cfg` 之前双扇区烧录校验 `144,708 B OK`；原始记录见 `gimbal_dual_all_green_20261225.log`）：
    - `configuration_valid=true, output_gate=true, port.output_allowed=true, motors_confirmed_off=true, enabled_mask=0, needs_off=true`（安全待 `S2` OFF→MANUAL 解锁）。
    - Pitch `DM4310 (0x04/0x54)`：`DM_MIT_READY`, `mode_confirmed=true`, `fault=0`, `sent=296 / rx=296`, `mechanical_rad=-0.701`, `on=false`, `temp=24/22°C`。
    - Yaw `HT5036 (id=1)`：`HT_DRIVE_READY`, `model_confirmed=true`, `fault=0`, `ht_sent=272 / rx=272`, `mode=1`, `fault_code=0`, `pos_raw=2709`。
    - CAN2 `CLASSIC_1M`：`ECR=0 (TEC=0, REC=0)`, `rejected=0, ht_rejected=0, aborted=0, overflow=0`。
    - BMI088（`{2, -1, 3}`）：`valid=true, calibration_count=1000, valid_for_control=true, roll=-0.0015 rad (-0.09°), pitch=-0.6797 rad (-38.94°)`。
    - DT7（`UART5`）：`valid=true, sequence=418, centered=true, s1=3, s2=1`。

- **完成 ≤ 3.72° 实板 BMI088 + 双电机轴向辨识，写入 `GIMBAL_IMU_AXIS_MAP {2, -1, 3}` 并回刷验证只读版固件二（`GIMBAL_ENABLE_MOTOR_OUTPUT=0`）。**
  - 在 `damiao_pure - 副本` 新增 `HT_IMU_AXIS_ID` 安全辨识固件（`CLASSIC_1M`、`≤ 3.72°` 命令 / `4.70°` 硬中止、Pitch 仅允许相对下限上抬并软着陆回零失能后再动 Yaw，并附 SWD 指令邮箱以绕开偶发 BT RFCOMM 连接超时）。原始记录见会话日志 `imu_axis_id_live_20261225.log`。
  - **实测结果**：
    - 预检（上电 ~2 s 后）：`imu_ok=1 n=500 a_norm=9684 mm/s² a_boot=(149,5978,7618)`；`dm_ok=1 st=0 p0_raw=-368 mrad (rel=-694 mrad) timeout_reg=2000 br=4 temp=24/22°C`（注：本次 MCU 复位后上电即读回 `TIMEOUT=2000` 与 `CAN_BR=4`，仍建议在整机 24V 电池完全断电重启后再复核一次；下限位读数 `-0.694 rad` 略低于此前记录的 `-0.662 rad`，当前 `GIMBAL_PITCH_MIN_RAD=-0.66f` 保持更保守未放宽）；`ht_ok=1 mode=0x01 fault=0 y0_raw=2773 tec=0 rec=0`。
    - Pitch 微抬（`abort=NONE`）：`dp_hold=+40 mrad (+2.29°)`、`dp_max=+42 mrad`、`dp_min=0`、`v_max=110 mrad/s`、`tqe_hold=1.145 Nm`、`tqe_cmd_max=1.179 Nm`、`rx=2134/2150`；`a_rest=(153,5980,7616)`、`a_hold=(136,5682,7838)`、`a_ret=(154,5973,7622)`（回位误差 ≤ 7 mm/s²）；`ig_pitch_up=(-29,1,-1) mrad`、`ig_pitch_dn=(26,-1,0) mrad`。`u_pitch=[-0.9988,0.0344,-0.0344]`，`da_meas` 与 `-ig_pitch_up × a_rest` 余弦相似度 `0.9997`，加速度倾角变化 `+38.4 mrad` 对照 `DM4310` `+40.0 mrad`。
    - Yaw 微摆：`dy_pos=+66 mrad (+3.78°)`、`dy_max_abs=67 mrad`、`v_max=163 mrad/s`、`a_base=(151,5970,7618)`、`ig_yaw_pos=(2,39,50) mrad`、`ig_yaw_pos_ret=(-1,-39,-51) mrad`、`ig_yaw_neg=(-1,-32,-41) mrad`。在 Y4 负向摆动第 `1606/2500` 拍触发 `HT_RX_TIMEOUT`（`1200 us` 忙等窗连续 6 拍未回包，`rx=1600/1606`, `TEC=0 REC=0`）并安全停机；终态 `dm_st=0 ht_mode=0x01 ht_vel=7`。
  - **轴映射与方向结论**：
    - `application/gimbal_dual/gimbal_imu_config.h` 更新为右手正交映射 **`GIMBAL_IMU_AXIS_MAP {2, -1, 3}`**（`det=+1`，`body X=+sensor Y`、`body Y=-sensor X`、`body Z=+sensor Z`）。`GIMBAL_PITCH_DIRECTION=1`（上抬为正）与 `GIMBAL_YAW_HT_DIRECTION=1`（逆时针为 `+Z_world` 正）均已验证，保持不变；`YawVelCascadeEstimateWorldRate3D` 正向积分 `+63.4 mrad`（`attitude.c` ZYX `+63.6 mrad`）对照 `HT5036` `+66.0 mrad`（比例 `0.964`）。
    - 保持 `GIMBAL_ENABLE_MOTOR_OUTPUT=0`、`GIMBAL_YAW_HT_PROTOCOL_CONFIRMED=0`、`GIMBAL_YAW_HT_ENCODER_CONFIRMED=0`。
  - **离线与回刷验证**：`check_architecture.py`（110 文件）、`verify_portable_arm.py`（9 Cortex-M7 对象）与 `make -f Makefile.gimbal -j`（`text=144308, data=348, bss=91880`）均通过；`WORKAREASIZE 0` 双扇区回刷只读版固件二校验 `144,660 B OK`；因当次 `JDY-31-SPP` RFCOMM 连接超时，经只读 SWD+GDB 直读运行中 `gimbal_imu.c::published` 与 `gimbal.c::published` 确认：`sensor_state=BMI088_SENSOR_READY, sensor_fault=0, sample_count=25232, calibration_count=1000, state=ATTITUDE_TRACKING, valid=true, roll_rad=-0.01950 (-1.12°), pitch_rad=-0.66458 (-38.08°), yaw_rad=0.00580, temp=33.75°C, output_gate=false, cycles=25326`（`gimbal_dual_axismap_live_20261225.log`）。

- **双轴云台（模式二 `gimbal_dual`）完成 CAN2 `CLASSIC_1M` 选型、蓝牙 `USART10` 接入、Pitch 限位收紧及只读观察版实板首启验证（`GIMBAL_ENABLE_MOTOR_OUTPUT=0`）。**
  - **实板 CAN2 总线矩阵对比（`damiao_pure - 副本` 全失能探测，`HT5036 id=1` + `DM4310 0x04/0x54`，无拨弹）**：
    - `DM4310`（`HW=V003`, `SW=5105`）支持 `TIMEOUT=2000 (100 ms)` 与 RAM 切至 `CAN_BR=9 (FD 1M/5M BRS)`；但即使 STM32 发 `FD_NO_BRS`，`CAN_BR=9` 下的达妙仍以 `BRS=1` 5M 回包。在 `DataPrescaler=1`（24 TQ）下实测 `70.8% -> 105/200`、`75.0% -> 185/200 (REC=96)`、`79.2% -> 160/200`（`DM_ONLY 73/100`），STM32 `TEC=0` 但 `TDCV=27 cycles (225 ns > 200 ns bit period)` 导致达妙接收端 5M 丢包 `7.5%~27%`。
    - **`CLASSIC_1M` 200 帧 @ 500 Hz 共线零错**：`HT5036 rx=200/200`（`rtt_avg=265/max=267 us`），`DM4310 rx=200/200`（`rtt_avg=249/max=259 us`），`cyc_us_avg=533/2000 us`（负载约 `26.7%`），`TEC=0 REC=0 LEC=0 EP=0 EW=0 BO=0`。已将 `DM4310` 切回 `CAN_BR=4` 并写入 `TIMEOUT=2000`（RAM 读回通过）；`0xAA 0x01` 存 Flash 返回 `NO_ACK`，后续开启 Pitch 闭环前须断电复查或使用达妙调试助手持久化确认。
  - **代码改动**：
    - `module/ht_fdcan/{ht_fdcan.h,ht_fdcan.c,ht_fdcan_drive.h,ht_fdcan_drive.c}`：新增向后兼容 `classic_can`（`TINT16` 4B `0x1C`、8B `0x0B`、`0x04` FW 版本身份确认、`int16` 连续多圈展开，Classic 下禁用 MIT `0x21` 并将 `torque_feedback_valid` 恒置 `false`）。
    - `bsp/dual_gimbal_port/{dual_gimbal_port.h,dual_gimbal_port.c}`：切至 `FDCAN2`（`PB5/PB6` `VERY_HIGH`，全球过滤同时接收标准帧与扩展帧），接入 `DualPortSendHt` / `DualPortPopHtCan` 与 `USART10` 中断分发。
    - `application/bench_features.h`、`bsp/bt_console_port/bt_console_port.c` 及 `application/gimbal_dual/{build.mk,robot.c,robot_task.c,dual_diagnostics.c}`：在 `BENCH_ENABLE_HOST_TRACK=0` 时独占挂载 `USART10`（`PE2=RX / PE3=TX`, `115200 8N1`）蓝牙双通道控制台并新增 `bt status` 命令。
    - `application/gimbal_dual/{gimbal_dual_config.h,hardware_config.c,gimbal.c}`：启用 `GIMBAL_YAW_HT_CLASSIC_CAN=1`、绑定 `send_ht` 与接收泵；Pitch 填入实测参数并收紧限位（`0x04/0x54`, `PMAX=3.14`, `zero=0.326`, `MIN=-0.66 / MAX=+0.78 / margin=0.05`, `limit=4.0 Nm`, `gravity=1.18 Nm`, `Kp=12.0 / Kv=0.60 / Ki=0.0`, `eso_gain=0.0` 影子观测）；保持 `GIMBAL_ENABLE_MOTOR_OUTPUT=0` 与 Yaw 确认位 `0`。
    - 实板排查并修复两处 BMI088 问题：`bsp/imu_port/imu_port.c` 将 `IMU_SPI_TIMEOUT_MS` 从 `1U` 放宽至 `10U` 消除 1 ms tick 边沿误报 `SPI_IO`；`application/gimbal_dual/gimbal_imu_config.h` 将静止校准跨度 `stationary_gyro_span` / `stationary_accel_span` 从 `0.01/0.2` 调整为 `0.04/0.6`。
  - **离线验证**：`check_architecture.py`（110 文件）、`verify_portable_arm.py`（9 Cortex-M7 对象）、严格 C11+ASan/UBSan（`test_ht_fdcan`、`test_ht_fdcan_drive` 含 Classic 1M 与 `±32767` 多圈展开、`test_yaw_velocity_cascade`、`test_yaw_c2_integration`）、`test_attitude`、`test_reference_mount`、`make -f Makefile.gimbal -j`（`text=144308, data=348, bss=91880`）与 `make -f Makefile.friction -j`（`text=192452, data=1516, bss=124016`）全部通过。
  - **实板只读验证**（`WORKAREASIZE 0` 无线烧录校验 `144,660 B OK`；`USART10` 蓝牙实测）：
    - 控制周期稳定 `500 Hz`（`calls=11303, interval_ms=2, max_interval_ms=2, over_limit=0, same_ms=0`），`gate=0 port_tx=0`。
    - BMI088：`sensor_stage=READY, sensor_fault=0x0, samples=11835, calibration=1000/1000, angles valid=1 heading=1 continuous=1, roll=746 mrad, pitch=-38 mrad, yaw=-7 mrad, temp=26.25°C`（注：静止 `roll≈42.7°`，须手动俯仰/偏航验证 `GIMBAL_IMU_AXIS_MAP`）。
    - `CAN2` 监听：`readable=1 started=1 bitrate=1000000 TEC=0 REC=0 bus_off=0`。
    - 蓝牙 `USART10`：`started=1 baud=115200 tx_acc_B=24131 tx_done_B=24131 drop_B=0 ovf=0 err=0 rearm=0`。
    - 待完成：打开 DT7 确认 `UART5` 遥控输入；手动核对 BMI088 轴向正负号；确认 `DM4310 TIMEOUT=2000` 持久化；单轴开启 Pitch 闭环（`eso_gain=0.0` 起步）→ Yaw C2 → 双轴联调。

- **双轴云台正式接入 Yaw C2（`0x1C` 速度级联 + 三维底座角速度前馈）控制架构，维持输出默认锁闭。**
  - 先将此前未提交改动分两笔干净提交并推送 `origin/main`：`548e5d2`（`friction_bench` 咬弹后慢速预上膛与射击日志）、`b152ca3`（`ht_fdcan` 离线编解码、状态机与 P0 安全证据）。
  - 新增纯 C11 可移植外环模块 `module/yaw_velocity_cascade/{yaw_velocity_cascade.h,yaw_velocity_cascade.c,README.md}`：实现 $\omega_{\text{cmd}} = \omega_r - (\omega_{\text{imu},z}^W - \dot{q}_y) + K_p(\psi_r - \psi_{\text{imu}})$（不含外环积分、不混用力矩 ESO）、ZYX 三维世界系 Z 轴角速度投影、可选一阶低通、速度限幅（默认额定 `50 rpm`、硬上限 `65 rpm`）、加速度斜率限制、软/硬限位与故障锁存。
  - 在 `application/gimbal_control` 和 `application/gimbal_dual` 中接入 `GIMBAL_YAW_CTRL_VELOCITY_CASCADE` 路径，默认配置写入已实测的 `HTDW-5036-02-CNE` 参数（`motor_id=1`, `"5036_02"`, `kp_out=4.5 s⁻¹`, `vel_limit=50 rpm`, `tqe_limit=5.5 Nm`, `time_out_max=100 ms`），Pitch 继续保留达妙 `DM4310` MIT 纯力矩 LQR + 重力补偿。`GIMBAL_ENABLE_MOTOR_OUTPUT`、`GIMBAL_YAW_HT_PROTOCOL_CONFIRMED`、`GIMBAL_YAW_HT_ENCODER_CONFIRMED` 均保持 `0`，`send_ht = NULL`，未标定实机前默认拒绝输出。
  - 新增 `tests/yaw_velocity_cascade/test_yaw_velocity_cascade.c` 和 `tests/gimbal_dual/test_yaw_c2_integration.c`（覆盖 3D 底座 `30/45 rpm @ 35°` 俯仰稳定、`mode=0x06` 过渡态、1 拍延迟 `0x15` 故障锁存与恢复、双轴联停及 RAM 调参），并更新 `tests/CMakeLists.txt`、`tests/check_architecture.py`、`tools/offline/verify_portable_arm.py` 与 `module/ht_fdcan/README.md`（补录 `tqe_limit: 3.0 -> 5.5 Nm` 与 64.79 s 满载实测）。
  - 待实物完成：两颗 `DM4310` 与 `HT5036` 的 `CAN2` 统一 `1M/5M FD` 共线、DM4310 `TIMEOUT` 保护启用、满载逐拍波形辨识、`enc_out` 核实与 `bsp/` CAN2 FD 发送端口绑定。

- **解耦 Pitch DBUS 观测通道与摩擦轮控制权切换，并加固堵转与下限位稳定性。** 在 `friction_remote_bench.{c,h}` 新增独立只读 `observed_input`/`observed_online` 通道，避免 `source usb` / `source remote` 触发 `FrictionRemoteInvalidate` 连带把 `pitch_aim` 判为遥控离线而瞬间断电砸底；同时移除 `pitch_aim_core.c` 软限位夹紧时的整器清零并将 `PITCH_AIM_MIN_RAD` 放宽至 `-0.85f`；`tools/friction/auto_fire_5000.py` 增加 0.5 s 堵转急停与 Pitch 掉使能预检并固定根目录 `logs/` 输出。主机测试（`test_pitch_aim`、`test_bt_console_port`、`test_application`）、`check_architecture.py`（102 文件）、`make -f Makefile.friction -j8`（`text=177632, data=1516, bss=116712`）、`make -f Makefile.gimbal -j8` 与 `flash-tools flash-powerdebugger` 无线烧录及回读校验通过；实板带弹运行待后续执行。

- **新增实弹发射 1-kHz 窗口遥测 `fire_telemetry` 与蓝牙实时记录器 `tools/friction/bt_fire_logger.py`。** 已在源码中恢复 `FEEDER_BENCH_STANDALONE_DRY_RUN=0`（单发需等三摩擦轮就绪），并新增 `application/friction_bench/fire_telemetry.{c,h}`（汇总三轮 1-ms 最小/最大转速与电流峰值、拨盘扭矩峰值、Pitch 俯仰晃动与误差，提供 `flog`/`flog reset`）。同时 `tools/friction/bt_fire_logger.py` 已实现双协议自动兼容（支持 `flog` 及既有板载 `log 2`+`feed status`+`pitch status` 回退），已在实机 `JDY-31-SPP` 上验证通过。

- **`friction_bench` 接入 UART7 蓝牙串口双通道控制台（`115200 bps` 8N1）并放宽 Pitch 下限。** 新增 `bsp/bt_console_port/bt_console_port.{c,h}`（中断收发、`PE7` 开启上拉、`BT_CONSOLE_TX_GAP_MS=40U` 分包节流防 `JDY-31-SPP` 缓冲溢出，`BENCH_ENABLE_BT_UART7=1` / `BT_UART7_BAUDRATE=115200U`），并通过 `DiagnosticsAttachSecondaryConsole()` 与原生 USB CDC 并行挂载到同一 `DiagnosticsPoll()` 诊断任务；同时将 `pitch_aim_config.h` 的 `PITCH_AIM_MIN_RAD` 从 `-0.72f` 放宽至 `-0.80f`（消除自然下垂 `-720 mrad` 触发 `0x10` 越限）。已通过主机 C11 单测（含 TX 节流与双通道隔离）、`check_architecture.py`（102 文件）、ARM 编译、`flash-tools flash-powerdebugger` 无线烧录与校验，以及实板 `JDY-31-SPP`（`20:26:41:ED:CC:57` RFCOMM Channel 1 直连）实时回读验证：`pitch status` 显示 `min_mrad=-800`、`active=0x2`（无越限），`status raw` 完整返回 3,525 字节至 `=== end #6 complete=1 ===`。

**`friction_bench` 临时接入 Pitch 枪管俯仰指向控制。** 在不改动 `gimbal_dual`、三摩擦轮与 4310 拨弹盘的前提下，新增 `bsp/pitch_port`（FDCAN2 `0x04`/`0x54`，与拨弹共用 CAN2）、可移植纯控制核心 `application/friction_bench/pitch_aim_core.{c,h}`（复用 `gimbal_trajectory` + `gimbal_lqr_eso` 的 `gimbal_controller`）及 `pitch_aim.{c,h}`，由 DT7 右摇杆上下（`CH1`）速度模式控制俯仰、松手保持。2026-12-03 实机上板完成验证：读取电机内部寄存器 `PMAX=3.14 rad / VMAX=30 rad/s / TMAX=10 Nm`，实测水平零点 `0.326 rad`、无扶持自然最低 `-0.662 rad`、最高 `+0.784 rad`，修正 `dm_mit_drive.c` 1 kHz 同毫秒量化跳变误报（`DM_DRIVE_POSITION`）后通过 USB 从最低位无扶持抬起过水平至 `+0.224 rad`（稳态水平力矩实测 `1.18 Nm`，温度 `25°C`，`fault=0x0`），已将 `PITCH_AIM_GRAVITY_COS_NM=1.18f`、`kp=12.0 / kv=0.50 / ki=1.5` 与 `MIN_RAD=-0.72f` 写入默认配置并编译烧录。

---

（以下为此前记录：最近更新于 2026-12-01。）

新增主机用例 `virtual_lqr_camera`，每 2 ms 在合成负载上运行原版 Yaw 与 Pitch 控制器。覆盖 Pitch 单轴、双轴分开给定参考角、固定负载扰动、软限位、姿态超时、锁存与显式复位后的零力矩预热。该用例直接使用仿真参数，不绑定 DT7、CAN 或实机。当前固件配置记录了用户给定的 Pitch MIT 量程，两轴输出力矩预算均为零。[测试源码](../tests/virtual_gimbal/test_lqr_camera.c)

在该假设模型上，对最后 1 秒的 500 帧取平均绝对误差，关闭 ESO 补偿时 Pitch 为 0.00116446 rad，开启时为 0.00000028 rad。该阶段的干净源码快照通过 150 项 CTest，两个现有云台 ARM 构建均无警告。本机工作区另含一个未提交测试，该环境的完整离线验证为 151 项通过。架构检查覆盖 98 个文件。

**独立相机云台。** 正式云台应用关闭视觉输入并移除了视觉 UART 接收队列。DT7 的原 AUTO 档会撤销手动授权，须重新回中 OFF。LQR 和 ESO 诊断与三组上游主机测试改为使用仓库内的 `3cf6338` 源码，已在没有同级工程的临时目录编译。现有两个云台构建仍保留，2 ms 实机任务仍使用 P/PI。

用户已指定云台 Pitch 电机为达妙 DM4310（MIT），Yaw 型号待确认。本次增加板载 BMI088 的只读 USB 遥测行，并记录首启时应留存的实板证据。当前仍有观察和待标定控制两个云台构建，2 ms 电机控制任务使用 P/PI。实板样本尚未取得。[云台首启清单](gimbal/first-boot.md)

此前的板载遥测阶段运行 `python3 tests/verify_offline.py`，148 项主机测试全部通过。`tests/check_architecture.py` 通过，覆盖 92 个维护范围内的文件。两个现有云台固件分别在空构建目录完成 ARM 编译，无警告。观察版的反汇编显示 `DualGimbalStep` 调用 `AxisStep`，后者调用 `GimbalServoStep`。

**云台选定的 LQR 状态反馈与 ESO 扰动补偿已接入 H723 观察固件的板载 BMI088 采样路径。** USB 查询 `lqr imu` 用最近 32 帧板上姿态和实际间隔计算两轴模型的反馈与扰动估计峰值。`lqr` 保留原有 12 帧固定数据自测。主机使用 SPI 模拟器验证了姿态采集、两轴模型计算和故障退出，并验证了 USB 查询。两个云台固件均已编译，尚未烧录或取得实板回包。实时电机控制使用 P/PI。具体数据来源和命令见[云台说明](gimbal/README.md)。

**2026-11-24 电机选型记录。** 拨盘用 4310，云台电机暂定，控制逻辑优先。4310 的厂商和具体版本当时尚未确认。下文的 M3508 是拨盘旧方案，云台文档中的 DM4310 是现有软件参考。

用户授权本轮完成以下代码，并在每个验证通过的阶段提交、推送当前开发分支：

| 阶段 | 状态 |
| --- | --- |
| 维护与回归入口整理 | 已完成；102 项主机测试、8 种 ARM 构建通过，见 maintenance-20261022 |
| 云台连续记录、故障冻结与只读 USB 分页导出 | 已实现，主机与两个云台 ARM 构建通过 |
| PC 日志分析及硬件配置检查 | 已实现，工具测试通过；见 [记录器说明](gimbal/recorder.md) |
| 独立 M3508 拨弹核心与虚拟负载 | 已实现，24 组假设负载及故障测试通过；不接入实机 |
| 视觉协议生成、检查与离线回放 | 已实现，实际生产解析/控制/MIT/虚拟反馈全链路回放通过 |
| 离线发射许可判定 | 已实现，单索引预算/事务租约/故障重授权测试通过；不联合实际任务 |

云台、三摩擦轮各自开发与验证，最后再联合。拨弹核心与许可判定仅用于离线测试；不得新增正式构建应用或占用既有 CAN 所有权。
硬件输出默认禁止，不烧录、不连接设备，不填入假定的物理标定值。仿真参数必须标记为假设值。
主机测试、ARM 编译、实物验证和比赛性能分开记录。当前无实物，后两项始终待验证。

长期需求与安全边界见根目录 [AGENTS.md](../AGENTS.md)。历史维护证据见 [维护记录](architecture/maintenance-20261022.md)。

GitHub 同步：首次阶段本地提交 bb336c4 已保存；HTTPS 推送因终端缺少登录凭据失败，已告知用户。后续提交仍本地保留，登录完成后普通 push（禁止强推）。

记录器补充实际 GimbalTask 回归后发现启动未就绪会提前冻结，已改为首次健康输入后触发。修正后完整主机回归 105/105 通过，两个云台 ARM 构建通过（控制版 text/data/bss=117036/352/79336 字节）。原始本地日志见 /tmp/fashejigou-ctest.log 与 /tmp/fashejigou-{observe,control}.log；最终交付另存版本化汇总。

最终验证：111/111 主机 CTest、8/8 ARM 配置通过，6 项新核心 sanitizer 通过。USB 关闭时去掉 20,528 字节记录 RAM；连续读取补齐覆盖/复位/缺行/数值检查。24 组拨弹和 8 组视觉数据见 [最终交付与量化报告](offline/extensions-20261023.md)。硬件检查仍有 81 项未确认；1.5 Hz 假设目标跟踪效果不足，不能当性能验收。

代码阶段提交：bb336c4（维护与记忆）、74073c0（记录器）、8da9228（启动冻结修正）、e748ad6（离线拨弹/许可/视觉）、a3a55ce（USB 裁剪及采集加固）。推送仍缺 Git HTTPS/SSH 凭据；无后台上传服务，后续每个已验证阶段继续普通提交并推送，禁止强推。

## 2026-10-23 继续开发：测量与离线分析

- 摩擦轮原始 USB 日志分析器已实现：从生产日志格式读取，验证完整性/单位/版本，按目标、来源、修订、故障分段，输出 JSON/Markdown 指标与问题行。13 个 Python 测试方法通过；只读文件，不连接串口。
- 双光电门测速核心和单索引—光电通过关联已实现：回绕、漏门、反向/重复、重叠、数值异常、计时/队列丢失、超时、重复事务均有测试。未确认通过不会退款，恢复不能自动重新预留。
- 生产拨弹控制器 + 假设机械负载 + 合成捕获边沿联测：3 个 SINGLE 索引、3 对光电事件、3 个关联通过；不是光学或弹道模型。358 组时间间隔扫描最大浮点计算误差 7.50165219e-06 m/s，只验证算术，不代表传感器精度。
- 最终 115/115 CTest、8/8 ARM 构建检查、4/4 sanitizer 检查通过；4 个离线核心另行通过 Cortex-M7 hard-float 对象编译。正式固件大小和输出门槛未改变，新模块不链接到实机任务。

入口：[摩擦轮分析](../tools/friction/README.md)、[测速/关联接口](feeder/shot-observation.md)。本地完整回归记录：`build/offline-measurements-20261023/host-final/20261023T052957Z-4ab17c65/report.json`。

尚未实现/确认：自动实机试验执行器、摩擦轮板端毫秒级记录、测速捕获 BSP、真实出弹的排空确认、裁判预算所有权及原始协议绑定、实机电机适配与物理标定。先各自验证、最后联合的约定继续有效。所有实物与比赛性能仍待验证。

本阶段代码提交 `44a2c06`；[交付与量化报告](offline/measurements-20261023.md)及同名 JSON 已保存。再次尝试 GitHub 推送仍缺 HTTPS 凭据；本地提交成功不等于远端同步成功。

## 2026-10-23 后续完成：摩擦轮任务记录

正式 FrictionTask 已接入 256 条任务快照记录，标称每毫秒一条，故障后保留 64 条再冻结；健康反馈出现前不自动触发。USB 提供 scope 查询/分页和单向的诊断冻结请求，控制授权与 PID 保持独立。关闭 USB 时同时裁掉缓冲。它是滤波反馈的任务快照，IRQ 原始高速采样仍待实现。

[使用及接口说明](friction-scope.md)覆盖冻结、离线分析与导出；电脑只在明确指定 --freeze 时请求诊断冻结，默认仅导出已经冻结的窗口。冻结不会停电机、续租、清故障或修改控制参数。

最终验证：**121/121 CTest、9/9 ARM 构建配置、5/5 ASan+UBSan 检查通过**。记录器新增 BSS **39,992 B**；摩擦轮 text/data/bss=137028/1512/92024 B，两个云台镜像保持不变。单独编译了带 -fstack-usage 的摩擦轮版本，四个记录调用函数静态帧合计 848 B；实际高水位与执行时间仍未实测。

真实生产格式夹具经假串口导出后：3 条任务快照、总跨度 2 ms、间隔 1 ms，但每轮只有 1 次反馈时间戳变化；工具没有将 3 条快照冒充 3 帧新 CAN。合成 1000 / 999.125 RPM 输入给出 RMSE 0.875 RPM，仅验证数据链/公式。

仍待完成：自动试验执行器、IRQ 级滤波前数据、实测模型拟合、裁判预算和真实出弹/驱动适配；硬件接线/参数确认、烧录和比赛验收没有进行。云台、摩擦轮仍分别调试，最后再联合。

记录器代码提交 `797cb07`；[本阶段验证报告](offline/friction-scope-20261023.md)及同名 JSON 已保存。再次普通推送失败，原因仍为 Git HTTPS 凭据不可用；本地代码与文档已保留。

## 2026-10-24 继续开发：CAN 反馈诊断

已把 DJI 接收回调中的逐帧计数、拒收计数、滤波前物理 RPM/电流、编码器和方向接入正式摩擦轮任务快照，USB scope 升为 schema=2；新版 PC 工具兼容旧文件。原始值与滤波值在同一次原子读取取得，控制 PID、命令授权及冻结语义保持原有行为。无效长度/编码器值不进入滤波或刷新在线时间。

同毫秒新增 4 帧的串联测试正确识别 4 帧，标明 3 帧原始值未单独保留；它是带帧计数的任务快照，独立 IRQ 全速逐帧环形缓冲仍未实现。持续异常反馈触发超时失能，恢复后仍需新的 OFF 授权。云台/摩擦轮仍独立，无实机 IO、烧录或硬件参数变更。

最终验证数据、复现命令、内存和栈变化见 [反馈诊断验证](offline/friction-rx-20261024.md)。硬件反馈率、IRQ/任务耗时、USB 吞吐、动态栈高水位及比赛性能均待实测。自动试验执行器、实测模型拟合、裁判预算和真实拨弹/测速硬件适配继续待完成。

本阶段代码与报告提交 `6c5b40a`。最终 **122/122 CTest、9/9 ARM 配置、6/6 ASan+UBSan、11 个 Python 测试方法通过**；记录器 52,280 B，控制记录四帧静态栈合计 1,000 B（不含完整调用链/异常，动态高水位待测）。普通 GitHub HTTPS 推送再次因缺少登录凭据失败，提交仍保存在当前本地分支，未宣称远端同步。

## 2026-10-25 继续开发：有界试验、虚拟摩擦轮与预算账本

- `module/bench_trial` 完成独立有界 RPM 计划核心，16 段上限、租约/反馈/温度/任务/事务保护、明确 OFF 再启动；未绑定实机串口或正式任务。
- `tests/virtual_friction` 复用正式 FrictionTask、DJI 速度 PI、CAN 编码和真实反馈解析，补齐三轮假设动力学、12 组对比、7 类故障和持续触限场景。任务故障后恢复输入不会自动重启试验。
- `tools/friction/identify_model.py` 提供文件离线模型比值拟合，验证时间、单位、方向和激励，包含训练/验证误差；不自动调参。合成轨迹用实际量化后的 CAN 指令和连续运动段验证，不能当电机实测辨识。
- `module/fire_budget` 实现保守预留账本，新来源快照不能抹掉未结算预留；与现有许可/虚拟拨弹离线联测。裁判原始协议、规则换算、结算因果绑定和跨复位持久化仍需后续确认。

使用入口：[摩擦轮试验/拟合](friction-trials.md)、[预算账本](feeder/budget-ledger.md)。新核心不进入三个正式固件，未更改实机调参值、硬件门槛或总线归属，未连接设备/烧录。完整数据见 [本阶段验证报告](offline/preparation-20261025.md)。

本阶段代码/测试/报告提交 `4f175a2`。最终 **137/137 CTest、9/9 ARM 构建、6/6 离线核心 ARM 对象及 15/15 ASan+UBSan 通过**。12 组假设模型对比、7 类故障、1 个持续触限场景均已执行；超载用例跟踪不足，报告明确保留 null 响应/稳定时间，不以有界性替代性能验收。普通 GitHub 推送再次因终端缺少 HTTPS 凭据失败；本地提交已保留，尚未同步远端。

## 2026-11-17 WaveLab 参数对接与离线自动搜索

用户选择电脑已有 WaveLab 作为后续调参入口。项目启动器 `tools/wavelab/start.sh` 复用其窗口及现有 Python 环境，新增“项目参数”页；没有覆盖 WaveLab 源码或读取/修改其原始设备日志。本机另建“WaveLab · 云台与摩擦轮”应用入口，与旧 J4310/MIT 入口分开。

- 两正式应用接入通用 USB ASCII `param` 协议：摩擦轮 13 项整组参数、双轴云台六增益；原任务各自消费邮箱。PC 检查固件/MCU 身份、完整快照、修订、CRC 和 float32 位模式。提交只发一次，等待实际 APPLIED 并读回；超时和协议异常后禁止复用该连接。
- 新协议只改 RAM。云台要求新鲜回中 OFF 和停用状态，应用后必须有接收时间晚于本次应用的新 OFF；不重建状态机、不清故障、不解除未标定/安装/输出门槛。摩擦轮继续用原整组参数准入和硬件限幅。三个正式构建入口与总线所有权保持独立。
- 界面支持保存/载入待审阅候选，文件导入不替换当前设备基线、不自动提交。已冻结 scope/record 可通过只读采集或文件导入转成 WaveLab 实验，保留原文、SHA256、异常和分段证据。
- 自动搜索只运行主机真实控制内核与假设动力学；默认摩擦轮 PI 9 候选、单轴云台 P/PI 36 候选。训练硬门槛、独立工况复测与基线保留流程已实现，不打开串口、不把仿真选择放入设备表或回写固件。
- UART10 生产适配目前仅发 VOFA 波形，不能接收旧 `friction_profiles.py` 协议；文档已修正，项目 USB `param` 是新独立接口。

使用与实现见 [WaveLab 工作台](wavelab.md)，参数分类、现有模型局限和分阶段实机路线见 [自动调参设计](wavelab-autotune.md)。实机有界激励、同步内部速度目标/参数快照、停止确认和恢复流程仍未接入；实物标定、拨弹接入、掉电存储及无人值守实机调参均未完成。

本阶段验证证据：

| 验证 | 实际结果 |
| --- | --- |
| 主机 CMake/CTest | 完整 146/146 通过；随后 PC 协议加固，受影响的两个 CTest 再次通过 |
| 参数客户端 | 17 个测试方法通过，含缺尾、乱序、错误 UID/序号、CRC、短写、重启与不明提交结果；实际 C 管道互通 2 项通过 |
| GUI | 已有 WaveLab Python 环境运行 6 项 Qt 测试通过；模拟串口读写、失败留证、候选文件、两类自动搜索和冻结记录导入，无设备访问 |
| 记录转换 | 14 项通过，包含生产摩擦轮格式器和真实 WaveLab 分析器；夹具明确为合成数据 |
| 自动搜索 | 11 项方法通过，两类完整默认搜索及 WaveLab 会话可分析；仅验证软件流程 |
| ARM 正式固件 | 三种全部构建成功；最终增量构建无 warning/error |
| UI | 离屏启动/截图检查通过，未打开串口 |

最终 ARM `text/data/bss` 字节数：friction_bench `140212/1512/104504`，gimbal_observe `120420/352/79488`，gimbal_controlled `120972/352/79488`。本机日志：`/tmp/wavelab-final-ctest.log`、`/tmp/wavelab-arm-{friction,observe,controlled}.log`；截图 `build/wavelab-ui/parameter-page.png`。本阶段未烧录、未使能、未进行实机响应或发射验证。

代码提交 `67b8447` 已保存在当前 `codex/gimbal-dual-control` 分支。沿用仓库历史 `AI Assistant <assistant@localhost>` 作为单次命令身份，未修改全局 Git 配置。普通推送 `origin HEAD` 因缺少 GitHub HTTPS 凭据失败（`could not read Username`），本阶段尚未同步 GitHub；没有强推。
