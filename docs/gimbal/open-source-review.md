# 双轴控制源码对照

2026-10-20，仅读取指定工程及相关源码，没有运行其固件或将参数搬到本机。
本机正式开发仍是 `fashejigou`。以下是本轮实际检查范围，不表示逐行审计全部仓库。

| 工程与固定版本 | 已读位置 | 借鉴与边界 |
| --- | --- | --- |
| [QDU-Robomaster/Gimbal](https://github.com/QDU-Robomaster/Gimbal/tree/502a9dba7737cd37cd2f48da901a76e9583d5ed2) | README、`Gimbal.hpp` 的线程/模式、双环、手动目标、前馈/限位部分 | 2 ms 组织、手动目标积分、陀螺反馈、模式捕获和机械角/空间角分离；不复制电机、安装轴向和增益 |
| [LamdaDay/YAW_Auto_Controller](https://github.com/LamdaDay/YAW_Auto_Controller/tree/665c5b4ab1067d6cb63122c120822f27502953e5) | README、`yaw_auto_lqr_eso_controller.c`、usage | 连续目标及速率/加速度、J/B/摩擦模型、LQR/三阶 ESO；模型参数需辨识，算法不代管报文时效。本工程异常 dt 直接停用，未采用名义 dt 回退 |
| [LYHrmer/gimbal-lqr-eso](https://github.com/LYHrmer/gimbal-lqr-eso/tree/3cf6338714413356f747c0b098112fe04e382b06) | README、`src/gimbal_controller.c`、`src/gimbal_coordinates.c`、DM4310 variant README、LQR/LESO testing 文档 | 控制器/坐标/输出适配分离，协议范围与安全输出分别管理，明确模型测试边界；不将其他下游或电机结果等同本机验证 |
| [yssickjgd/robowalker_train](https://github.com/yssickjgd/robowalker_train/tree/ef5a80641f1bde6dd07b09b3925ad6d45b038b8c) | 根 readme；MC02 `06_rmmotor/dm02_test_dmmotor_mit` 内 `dvc_motor_dm.cpp`、`alg_pid.cpp` | 对照 MIT 位打包、控制模式、反馈/在线计数和 PID 分工；未复制板级接线、阻塞流程或任务组织。大型仓库只读此相关子集 |

另对照达妙官方 [motor-sdk 的 DM_CAN.py](https://github.com/dmBots/motor-sdk/blob/main/Python%E4%BE%8B%E7%A8%8B/u2can/DM_CAN.py)
中的 MIT 编码：位置 16 位，速度/增益/力矩 12 位，Kp/Kd 分别按协议增益范围映射。
本工程只编码 Kp=Kd=0 的外部闭环力矩指令；官方示例的电机参数不能替代实物固件与范围确认。

决定：先建立可重复的 P/PI 基准和故障契约，用真实数据确认滤波、速度前馈、重力和惯量模型。
暂未接入 LQR/ESO，也不为它们预建复杂运行时切换框架。后续只有在同一组硬件、轨迹、温度、输出限制和延迟条件下，
可量化改善误差/超调/响应且不恶化故障行为时，再实现独立候选控制器与基准对照。
