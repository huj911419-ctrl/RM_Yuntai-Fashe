# 离线单索引预算账本

`module/fire_budget` 提供可移植、单任务拥有的保守额度账本；仅主机测试/ARM 对象编译，不链接三个正式固件，没有实际裁判 UART/规则解析、热量推算或发射输出。额度单位是**一次机械索引许可**，不是热量、频率或已确认弹丸数。

## 数据语义

上游提供独立确认后的 source_epoch、递增 sequence、原始接收时间、available_indexes 和 accounted_reservations。后者是本账本**累计预留中，上游可用额度计算已确定包含的数量**；必须有可审查的因果依据。不能根据新包、光电计数、机械完成、超时或通信恢复直接增加它。没有依据时保持 0 会更保守，但长期耗尽后不会自行恢复。

`outstanding = cumulative_reserved - accounted_reservations`；`remaining = max(0, available_indexes - outstanding)`。

每个新的有效来源快照发布一次不可变 `(budget_id,budget_indexes)`，其中 budget_indexes 在该快照接受时已扣除 outstanding。重复快照不刷新时间，不改变额度。进行新预留只减少 remaining、增加累计预留和 outstanding，不修改该快照的 budget_indexes。这样 FirePermission 可以在同一预算内继续自己的去重/消费；新的来源帧也不会把此前尚未结算的预留当成免费额度。

没有退款 API。OFF、发送失败、拨弹失败和未确认出弹均不退款；保守性优先于利用率。例：源额度 3、已预留 1、结算确认 0，即使连续收到一万份新快照，最多仍只剩 2。只有可信上游明确计入该预留后，才允许用新快照重算 outstanding。

## 授权、错误与接入次序

初始化策略默认不合法；必须给定预期来源会话、超时和允许的最大额度。首次需要新的明确健康 OFF，然后才可 Reserve。ID 按 uint32 半范围比较，重复的已接受预留返回 DUPLICATE，**只有 RESERVED 才表示新的额度提交**。失败请求也消费 ID，避免恢复后旧请求重试成为新许可。

来源丢失/超时、额度耗尽后，健康数据恢复也需要新的明确 OFF。OFF 不清累计数。来源会话变化、倒退/突变快照、结算水位倒退或大于累计预留、内部预算 ID 耗尽、计数溢出及时间反向属于硬故障；普通 OFF 无法清除，须停止所有机构并完成外部账务核对后才能建立新会话。不要在串口重连或超时中调用 Init，它会丢失在途账务。

未来组合层的顺序必须为：

1. 更新账本，向 FirePermission 提供当前健康状态、来源接收时间和不可变预算；需要启用 require_referee。
2. 更新 FirePermission。对 new_grant，用同一 request_id 调用 FireBudgetReserve。
3. 仅 RESERVED 成功时提交同 ID 的 Feeder SINGLE；后续重复租约不再次 Reserve，也不能转成 CONTINUOUS。
4. 若预留失败，必须撤销这次许可、锁定重授权，禁止把先前的 permitted 继续发给执行器。若后续发送/动作失败，保留已消费额度。
5. 明确操作者 OFF 分别进入各自的重授权流程；它不是自动重启信号。

`tests/fire_budget/test_contract.c` 演示单任务离线组合：401 次预算快照、3 次预留/3 次虚拟机械索引；前两个额度耗尽后，数据更新仍不授权，直到测试夹具提供明确结算证书并输入新的 OFF。结算证书是**假设输入**，不是已经实现的裁判适配器；机械索引也不是确认弹丸。

```bash
cmake -S tests -B build/host-tests
cmake --build build/host-tests -j8
ctest --test-dir build/host-tests -R 'fire_budget|fire_permission|fire_feeder_contract' --output-on-failure
python3 tools/offline/verify_portable_arm.py --output build/new-portable-arm
```

实机仍缺：本赛季/机器人类别规则选择、原始裁判报文到保守离散额度的换算、结算水位的因果绑定、跨重启持久化/保守恢复、真实发射确认与排空策略。没有填入任何比赛规则数值，也没有把通信缺失解释为允许发射。
