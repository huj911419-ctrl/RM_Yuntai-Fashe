# 可重复虚拟硬件

纯主机程序，无真实设备访问。实际生产代码：DBUS、vision_protocol_26、gimbal_vision、DualRuntime、DualGimbal、轨迹/P/PI/前馈、MIT 编解码/状态机、BMI088 协议/校准/姿态融合。

```bash
cmake -S tests -B build/host-tests
cmake --build build/host-tests -j8
ctest --test-dir build/host-tests --output-on-failure
build/host-tests/virtual_gimbal --scenario sine --csv build/sine.csv --summary build/sine.json
python3 tools/gimbal/run_virtual_suite.py --output build/virtual-gimbal-evidence
```

`--publish docs/gimbal/offline` 显式更新受版本管理的报告；普通测试不改文档。
117 个工况及完整参数命令保存在性能 JSON。固定种子默认 20261021；每个实验 12 s 模型时间，步长 1 ms，控制/IMU 2 ms，遥控/视觉 10 ms。
同一编译器/数学库可重复逐字节 CSV；脚本再次运行 sine 并比较 SHA256。

## 模型假设（全部未经 DM4310 实测）

| 参数 | 假设值/机制 |
|---|---|
| 两轴惯量 J | 各 0.02 kg·m² |
| 黏性阻尼 B | 各 0.05 N·m·s/rad |
| 摩擦 | 各 `0.008*tanh(joint_rate/0.02)` N·m |
| Pitch 重力 | `0.05*cos(pitch)` N·m |
| 模型执行器 | ±0.5 N·m，4 ms 一阶转矩响应 |
| 动力学 | `J*qdd = torque - B*qd - friction - gravity + disturbance`；Yaw 再扣除基座角加速度 |
| 模拟总线 | TX 1 ms，反馈 1 ms 延迟、2 ms 反馈；事件按截止时间及创建顺序稳定交付 |
| 模拟电机看门狗 | 80 ms 无命令失能；不声称真实驱动有同样配置 |
| 温度 | 初始 25°C，简单转矩平方温升/散热指标，非热模型辨识 |
| 电机协议夹具 | ESC 1/2，MASTER 17/18，PMAX12.5/VMAX30/TMAX10，外部传动1，方向+1，编码器包络25 rad |
| BMI088 | 重力向量与欧拉运动转换机体角速度，经过原始寄存器量化、真实 SPI 协议读取、1000 样本静止校准和姿态融合 |
| 噪声 | 固定 LCG 均匀零均值；陀螺幅值 0/0.001/0.003 rad/s，线加速度噪声幅值为其数值的10倍 m/s² |
| 负载变化 | J/B/摩擦/重力同时乘0.5/1/2；前馈辨识值不随模型负载自动改变 |

禁用时模型夹具支撑两轴、速度置零；实际无制动 Pitch 可能坠落，软件“安全停用”不等于机械支撑。
模型不包含三维惯量耦合、传感器杠杆臂线加速度、齿隙、弹性、电流环详细模型、反电动势、射击冲击或真实热保护。
CAN 模型不仿真位级仲裁/总线负载；真实 BSP 的 pending/partial enqueue/overflow 行为由独立假 HAL 测试覆盖。
运动/测量延迟模拟旧物理样本晚到，其本地接收时戳仍是到达时间；协议没有发送端采样时间，不能将它等同丢包超时。

控制夹具基线：角度P8、速度P0.12/I0.8、积分上限0.2 N·m、轨迹2 rad/s和5/10 rad/s²，Pitch±1 rad、软边界0.1 rad。
速度前馈默认开，重力/加速度前馈默认关。候选速度P0.5/I0.1+重力补偿只在实验命令启用；**这些值全部不进入 ARM 配置**。

## 覆盖和判定

- `test_runtime.c`：停用→模式回读→零力矩→使能→新鲜ON；错误模式、旧反馈、时钟回绕、编码器跳变、部分发送、同批STOP+RUN、单轴选择、参考会话门槛。
- `test_task.c`：正式 `GimbalTask`，原始接收队列 → 真运行层 → 模型电机 → 反馈；两轴实际运动、视觉解析成功、溢出双轴撤权。
- `test_port.c`：正式 BSP+假 HAL；观察版冲突宏仍禁止发送、禁用资源、CAN部分提交、pending保护、总线关闭、队列溢出、UART重启、原时戳。
- `test_hardware_profile.c`：真正未标定配置步进5000次，发送回调不可达。
- 仿真非故障活动周期断言两轴授权及 fault=0；每周期检查有限性、积分/力矩上限、停用零控制量。
- 15 类故障在6 s注入、6.6 s恢复。随后325个控制周期检查数据恢复不自动重启；7.4 s才给明确OFF。
- 特殊 jam 工况4–7 s锁轴，真实积分抗饱和/输出限幅后释放；饱和比例和积分峰值均记录。
- 参数扫描117工况；单独保留稳态/阶跃/遥控指标，未收敛为 null；候选有宽松的**模型回归**阈值，不是硬件验收阈值。

CSV 每轴一行，`measured_rad` 是模型真实空间角，`estimated_rad` 是 IMU 估计；`reference_rad` 是轨迹角。
`torque_nm` 是模型实际转矩（含量化与滞后），`enabled` 是软件授权，`motor_on` 是模型驱动状态。
`feedback_sequence` 是接收计数，不是线协议序号；实际丢帧以摘要 dropped 字段为准。

故障位定义见 `dual_gimbal.h`、`dm_mit_drive.h`。应用撤权与两电机模型OFF分别计时，特别是总线断开/任务停顿不能混为同一指标。
所有结果仅支持软件/离线结论。驱动超时、UART接线、IMU安装、标定及比赛性能必须在真实台架上验证。
