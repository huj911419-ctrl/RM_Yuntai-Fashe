# Yaw C2 速度级联外环模块（`yaw_velocity_cascade`）

纯 C11、无 HAL/RTOS/供应商头文件依赖、无全局可变状态的单拥有者 Yaw 轴外环控制器。输出单位为关节角速度（`rad/s`），对接高擎 S2 `HTDW-5036-02-CNE` 的 `0x1C` 内部速度 PI 环（配合 `module/ht_fdcan`）。

## 控制律（500 Hz）

```text
omega_z_world = -sin(pitch)*wx + cos(pitch)*sin(roll)*wy + cos(pitch)*cos(roll)*wz
omega_base    = omega_z_world - qdot_yaw         (可选一阶低通滤波)
omega_cmd     = omega_ref - omega_base + kp_out * (psi_ref - psi_imu)
```

- **不含外环积分**：电机内部 3 kHz `pi_vel`（当前出厂 `kp=7.5, ki=0.4`）已包含积分消除持续阻力误差；空载 45 rpm 旋转底座稳态均值偏差仅 `0.02°~0.07°`。
- **不混用力矩型 ESO**：ESO 估算量纲为力矩，不直接叠加进速度命令。
- **默认基线参数**（源自 2026-12-23 / 2026-12-24 实测）：
  - `kp_out_s = 4.5 s⁻¹`（满载 `±30° / 3.0 s` 64.79 s 连续运行 RMS `0.39°`，峰矩 `3.740 Nm`）
  - `velocity_limit_rad_s = 5.236 rad/s`（`50 rpm` 额定基线；软件硬上限 `65 rpm`，低于电机 Flash `66 rpm` 和 24 V 饱和区 `83 rpm`）
  - `velocity_slew_rad_s2 = 15.0 rad/s²`

## 保护与故障退出

- 配置零值、NaN/Inf、超 `65 rpm`、超 `kp_out` 范围、软限位余量非法均拒绝初始化。
- 输入过期、时间步越界、硬限位触及、测量速率越限、跟踪误差超限立即锁存故障并输出精确 `0.0f`，须显式调用 `YawVelCascadeReset()` 清除。
- 软限位触发时立即将向外运动的速度命令截断为 `0.0f`（绕过斜率限制，避免边界继续向外推）。
