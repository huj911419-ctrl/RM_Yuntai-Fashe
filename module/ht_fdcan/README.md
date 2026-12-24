# 高擎 S2（HTDW-5036-02-CNE）FDCAN 离线模块

纯 C11、无 HAL/RTOS/供应商头文件依赖的协议编解码（`ht_fdcan.c/.h`）与单拥有者非阻塞状态机（`ht_fdcan_drive.c/.h`）。本阶段仅用于主机单元测试、虚拟电机仿真和 Cortex-M7 目标文件编译，**尚未接入正式固件任务或 CAN2 总线**。

## 1. 实机台架证据（2026-12-23，DM-MC02 + 24 V 空载，隔离固件）

- **硬件身份**：节点 ID `1`，型号 `"5036_02"`，FW 原始字节 `04 01 08 00`（按官方 SDK v4.1.0 `patch, minor, major` 解析为 **`v0.8.1`**），HW `05 00 01 01`（`v1.1.0`）。
- **总线延迟**：`FD_BRS 1M/5M + TDC` 10/10 零错误（`TEC=0, REC=0`，回包 `BRS=1`）：
  - `0x1C` 速度帧（6 B → 16 B）：RTT **`201~215 μs`**（`1M/1M` 为 `413 μs`）
  - `0x21` MIT 帧（24 B → 16 B）：RTT **`238~247 μs`**（`1M/1M` 为 `598 μs`）
- **控制模式对比（500 Hz，1M/5M BRS）**：
  - **主选 C2（`0x1C` 速度级联）**：`1 Hz ±150 mrad` RMS **`2.4 mrad`**（滞后 `-0.3°`），`3 Hz` RMS **`14.3 mrad`**（增益 `1.132` 幅值放大为主因），`6 Hz ±50 mrad` RMS `22.0 mrad`（增益 `1.362`，暂不定义为高精度跟踪带宽）；`270°/s` 旋转底座误差均值 `+0.13°` / RMS **`4.5 mrad`**。
  - **研究分支 C1（`0x21` 混合阻抗）**：官方 `×2π×1000` 增益单位实测误差 1%~3%（`0.5/1.0/2.0/3.0 Nm/rad → 0.487/0.983/1.981/2.913`）；`interp_100ms` 锯齿波证实内部为**纯零阶保持（ZOH）**、不用 `v_des` 插补 `p_des`；无前馈时 `270°/s` 存在 `1.88°~2.41°` 摩擦偏置，但高频抖动仅 `0.35 mrad`。
  - **B（纯力矩）**：仅保留用于电机辨识。
- **转速与摩擦**：静摩擦 `~180~200 mNm`；24 V 空载饱和边界 **`±82.5~83.5 rpm`**（进入饱和后 `±3.0~3.8 Nm` 震荡）。官网额定 **`50 rpm`（`HT_FDCAN_RATED_SPEED_RAD_S`）** 为第一版保守基线，不把 83 rpm 当运行上限。
- **关键固件行为与 P0 安全验证（2026-12-23 `mjbots fdcanusb` 实测）**：
  1. **出厂配置快照**：`conf.servo.time_out_max = 0`（出厂关闭通信超时，此前静默 `2500 ms` `0x1C` 仍以 `3 rpm` 运转、`1500 ms` `0x21` 仍保持输出）、`tqe_limit = 100.0 Nm`、`cur_dq_limit = 16.0 A`、`vel_limit = 3.0 rev/s (180 rpm)`、`err_mode = 1`（`MODE_STOP` 惯性滑行停止）、`pos_limt = [-inf, +inf]`、`pid.pi_vel = (kp=7.5, ki=0.4)`、`enc_in.cali_flag = 1`、`enc_out.cali_flag = 0`。
  2. **RAM 行为实锤**：
     - `conf.servo.time_out_max` 单位为 **`ms`**（设 `100`：`50 ms` / `81.4 ms` 正常，`101.2 ms` 精准触发 `mode=0x04 (FAULT), fault=0x15 (TIME_OUT)`，力矩立刻归零并在约 `60 ms` 内惯性停稳）。
     - **只读 `0x00 0x0B` 轮询不会误喂狗**；**`0x1C` 与 `0x21` 均受超时保护**。
     - **故障严格锁存**：触发 `0x15` 后未发 `STOP` 连续发 3 帧 `0x1C (3 rpm)` 仍锁死在 `0x04 / 0x15` 不复活；显式发送 `STOP (0x01)` 后清回 `mode=0x01, fault=0x00`（**带 1 帧状态延迟**，`STOP` 当拍回包仍为 `0x04 / 0x15`，下一帧 `0x0B` 变为 `0x01 / 0x00`）。状态机在 `HT_DRIVE_FAULT` 内已保留 `STOP -> QUERY_STATE` 交替机制以兼容该延迟。
     - `conf.servo.tqe_limit` 单位为 **`Nm`**，对 **`0x1C` 与 `0x21` 同时强制生效**（设 `0.12 Nm` 时 `0x21 (+0.40 Nm)` 和 `0x1C (+3 rpm)` 均被钳制在 `0.107~0.137 Nm` 不动；放回 `0.50 Nm` 立刻恢复 `3.0 rpm` 平稳旋转）。
  3. **已写入 Flash 并通过 24 V 冷启动验证**（`03 03 02` ACK `03 00` + `03 03 01` 软重启 + 全树 `conf` 对比零副改动 + 拔插 24 V 电源复读）：
     - `conf.servo.time_out_max = 100`（`100 ms`）
     - `conf.servo.tqe_limit = 3.0`（`3.0 Nm` 台架保守上限；2026-12-24 满载阶段经 DM-MC02 `CAN2` 升至 **`5.5 Nm`** 并软重启校验 `FLASH_UPDATE=PASS`）
     - `conf.servo.vel_limit = 1.1`（`1.1 rev/s = 66 rpm`，挡在 24 V 饱和震荡区 `83 rpm` 以下）
  4. **满载云台连续运行证据（2026-12-24，`FD_BRS 1M/5M + TINT32`，500 Hz `0x1C`）**：
     - `±30°`、周期 `3.0 s`（`Kp_out=4.5 s⁻¹`，`tqe_limit=5.5 Nm`）连续运行 **`64.79 s`（`32395/32395` 零丢包）**，`rtt_max=223 μs`，`TEC=0 REC=0 BO=0`。
     - 实际摆幅 `-30.32° ~ +31.02°`，RMS 跟踪误差 **`0.39°`**，峰值转速 `14.91 rpm`，峰值力矩 **`3.740 Nm`**（距 `5.5 Nm` 余量 `1.76 Nm`）；SWD 暂停 >100 ms 实证满载下 `100 ms` 看门狗仍可靠触发停机。
  5. **启动过渡态 `mode = 0x06`（`CALIB_CUR_ZERO`）**：官方 `ht_motor_debug_pro` v0.9.0 确认为相电流零偏校准态（约 `4 ms`），同时解释了首次上电 `STOP` 偏置 `-295 mNm` 在进过一次运行态后回零至 `-8~+13 mNm`。状态机仅在 `STARTING` 窗口内允许 `HT_MODE_CALIB_CUR_ZERO` 并标记力矩无效，`RUNNING` 态出现立即锁存 `HT_FAULT_MODE`；**严禁固定减去 `350 mNm`**。

## 2. 帧格式与标度（29 位扩展 CAN-FD 帧，小端序）

- 发送 ID：`type | 0x8000 | motor_id`；接收 ID：`type | (motor_id << 8)`。
- `TINT32`（`0x20000`，多圈 Yaw 必选）：位置/速度 `100000 LSB/rev`、`LSB/(rev/s)`，力矩 `1000 LSB/Nm`，增益 `1000 LSB/(Nm/rev)`。
- 配置/遥测文本树通道：`MODE_CMD (0x02)`，TX ID `0x8000 | id`、`[0x02, len(cmd)+1] + cmd + '\0'`（FD 零填充），RX ID `motor_id << 8`、`[0x02, rx_len] + data`；写参数语法为 `data_s <path> 0 <val>`。
- 主机 `0x21` 使用 **SI 弧度制**（`Nm/rad`, `Nm·s/rad`），编码时自动按 `motor_gain_turn = (joint_gain / ratio²) × 2π` 换算后再乘线端倍率。
- 短帧全部预留零填充尾部（2 B → `[2..3]=0`，`0x1C` 6 B → `[6..7]=0`，`0x21` 22 B/24 B DLC → `[22..23]=0`）。

## 3. 输出许可门槛（fail-closed）

- 仅 `transport_confirmed` 允许型号/版本/状态查询与 `STOP`/`BRAKE`。
- C2 `0x1C` 必须同时满足：`transport_confirmed && velocity_protocol_confirmed && global_torque_limit_confirmed && comm_timeout_confirmed && encoder_confirmed`。
- C1 `0x21` 必须同时满足：`transport_confirmed && mit_protocol_confirmed && global_torque_limit_confirmed && comm_timeout_confirmed && encoder_confirmed`。
- 控制模式在 `HtFdcanDriveInit()` 时固定（`HT_CTRL_VELOCITY` 或 `HT_CTRL_MIT`），禁止运行中动态切换；误调另一模式的 Step 接口立即锁存 `HT_FAULT_CONFIG` 并下发 `STOP`。

## 4. 进度与仍待完成

- **已完成（台架）**：5036 电机端 **P0 通信超时（`100 ms`，锁存，24 V 冷启动保留）** 与 **全局限矩（`3.0 Nm`）/ 限速（`66 rpm`）** 验证闭环。
- **P0**：复核 `Pitch`（DM4310）上下机械限位坐标并补齐动态制动距离保护。
- **P1**：两台 DM4310 + 一台 5036 共挂 CAN2 的 **`1M/5M CAN-FD + TDC`** 兼容性实测；装云台带载后复核频响、温升、电压跌落、`tqe_limit`（按需上调至 `<= 6.0 Nm`）与 `pid.pi_vel`（当前出厂 `kp=7.5, ki=0.4`）。
- **P2**：BMI088 三轴映射、时间戳对齐、以及结合视觉目标流的双轴联动与长时漂移验证。
