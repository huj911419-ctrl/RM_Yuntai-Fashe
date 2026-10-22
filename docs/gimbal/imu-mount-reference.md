# IMU 安装参考研究：damiao_pure 副本

2026-10-22，用户指定 `/home/hjj/Development/Embedded/damiao_pure - 副本/application/gimbal/gimbal_control.c`，计划按照该工程的 IMU 方式安装。正式项目研究前检查点为 `b4f852c`，代码基线与 `688e5ec` 相同。

结论：计划将控制板刚性固定在 Pitch 随动平台，随 Yaw、Pitch 一起运动；正式项目需要处理两个工程不同的姿态坐标约定。当前仅确认安装参考和软件推导，未确认真实板卡朝向、轴符号或安装误差，硬件输出仍禁止。云台与摩擦轮继续分别调试，最后再联合。

## 参考代码实际采用什么

研究的是参考目录的**当前工作文件**，其中有未提交改动；没有修改、提交或烧录参考目录。相关文件 SHA256 和参考 HEAD 保存在 [研究证据](imu-reference-evidence.json)，不能仅凭该目录的 Git HEAD 复现这次读取内容。

| 位置（相对于参考目录） | 直接证据 |
|---|---|
| `application/gimbal/gimbal_control.h:66` | 明确写出 `Pitch=X rotation, Roll=Y rotation` |
| `application/gimbal/gimbal_control.c:23` | `GimbalEulerRates` 把三轴陀螺数据转换为 Yaw 和 X 轴 Pitch 的欧拉角速度 |
| `application/gimbal/gimbal_manual_config.h:34` | 安装 Yaw/Pitch/Roll 偏置都是 `0.0f` |
| `application/gimbal/2yaw_gimbal.c:55` | 初始化前把三个安装角传给 `INS_SetMounting` |
| `application/gimbal/2yaw_gimbal.c:96` | 控制角来自 `imu.yaw` 和 `imu.pitch`，从度转为 rad；速度来自欧拉角速度转换 |
| `module/imu/ins_task.c:239` | BMI088 原始 XYZ、扣除 gyro 零偏、保留原始传感器轴、安装变换、再进入 EKF |
| `module/algorithm/QuaternionEKF.c:201` | 实际 EKF 输出公式确认：Yaw 绕 Z，Pitch 是常规 ZYX 的 X 旋转，Roll 是 Y 旋转 |
| `application/gimbal/imu_uart_capture.md:60` | 要求板子固定在俯仰支架上、随 Pitch 运动，分别采集俯仰和偏航 |

用 `P` 表示参考工程 Pitch-X，`R` 表示其 Roll-Y，`gx/gy/gz` 为安装变换后的机体角速度，其代码计算：

```text
projection = sin(P)*gy + cos(P)*gz
yaw_rate   = projection / cos(R)
pitch_rate = gx + tan(R)*projection
```

所以不能在有俯仰时直接把 `gz` 当 Yaw 欧拉角速度。代码还拒绝非有限数与绝对值超过 60° 的 Roll-Y；这是它的运动范围保护，不是本项目的新限位参数。

参考工程使用 GM6020、DJI 输出命令和自己的编码器/方向/控制增益。它们不能替代本项目两台 DM4310 的 MIT 转矩参数。参考文档中的实机采样记录只属于参考装置，不能转记为新云台实测。

## 和正式项目的差异

| 项目 | 参考工程 | 本项目当前姿态接口 |
|---|---|---|
| X 旋转 | 命名 Pitch | 命名 Roll |
| Y 旋转 | 命名 Roll | 命名 Pitch |
| Z 旋转 | Yaw | Yaw |
| 姿态角接口单位 | INS 用度，控制入口转 rad | rad |
| 角速度 | 机体 gyro → 参考欧拉角速度 | 机体 gyro → `DualGimbalSetAttitude` 的 ZYX 欧拉角速度 |
| 传感器安装补偿 | 安装 Euler 矩阵，当前全 0 | 右手有符号轴置换，当前 `{1,2,3}` 仅作原始观察 |

直接使用当前恒等轴映射，绕传感器 X 俯仰会显示为本项目的 `roll_rad`，不能作为当前控制器期望的 `pitch_rad`。直接互换两个角字段也不完整：陀螺、加速度、四元数、欧拉速度和视觉参考系必须一致。

## 候选适配与离线验证

若按参考工程零安装偏置、相同芯片方向安装，并保留“正传感器 X 为正 Pitch、正传感器 Z 为正 Yaw”，一个右手坐标变换为：

```text
body X = -sensor Y
body Y = +sensor X
body Z = +sensor Z

axis_map = {-2, 1, 3}          // 候选；尚未写入正式配置
M = [ 0 -1  0
      1  0  0
      0  0  1 ]               // M*M^T=I，det(M)=+1
```

该变换应同时用于 gyro 和 accel，然后重新解算姿态。单纯交换 X/Y 得到行列式 −1，会把右手系变成镜像，当前姿态模块应拒绝。Yaw 在重新初始化后仍是新的相对航向，视觉必须建立对应的新参考会话。

新增主机测试 [test_reference_mount.c](../../tests/imu/test_reference_mount.c) 调用实际 `AttitudeUpdate → DualGimbalSetAttitude`，候选映射仅存在于测试实例中。先证明恒等映射把 X 轴倾转解释成 Roll，再验证候选映射下的双轴组合运动。

合成模型限定参考 Roll-Y=0，初始 Pitch 分别 −0.8、0、+0.8 rad，随后 `Pitch=初始值+0.1*sin(2t)`，Yaw 角速度 0.3 rad/s，周期 2 ms。三个场景各 2000 次，共 6000 次采样：

| 指标 | 实际结果 |
|---|---:|
| 两轴最大角度误差 | 0.000326753 rad，约 0.01872° |
| 两轴最大角速度误差 | 0.000112087 rad/s |
| 测试判据 | 两项均小于 0.003 |

这是合成输入下的坐标/离散积分校验，不是 IMU 精度、机械安装精度或实机跟踪指标。任意三维倾斜下，新旧欧拉角不能简单按字段互换；非正交安装误差也不能靠上述轴置换表示。

复现：

```bash
cmake -S tests -B build/host-tests
cmake --build build/host-tests -j8 --target imu_reference_mount
build/host-tests/imu_reference_mount
ctest --test-dir build/host-tests -R '^imu_reference_mount$' --output-on-failure
```

## 将来装板时确认什么

1. 板子确实刚性随 Pitch 平台一起运动；参考文件没有足够信息确定 USB 插口应朝哪边，不能只凭插口位置代替芯片轴向。
2. 电机保持停用，静止并分别手动转动 Pitch、Yaw，用本项目 USB `imu` 保存原始 gyro/accel 和姿态。对照正负方向、重力方向和交叉轴响应。
3. 静止、抬头、低头、左转、右转共同确认后，才选择实际 `axis_map`，检查与电机机械角/正转矩/遥控/视觉方向的一致性。
4. 确认安装、实测标定并记录参考编号，再按[实机清单](commissioning.md)处理硬件许可。只确定安装方案不能把 `MOUNTING_CONFIRMED`、`installation_confirmed` 或 `output_enabled` 改成真。

本轮生产 `gimbal_imu_config.h`、控制算法和硬件输出门槛均未改变；未烧录、未操作真实串口或电机。后续安装方案和物理确认记录分开保存在 [hardware-profile.json](hardware-profile.json)。
