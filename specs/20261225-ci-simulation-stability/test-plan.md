# 测试计划

范围：Linux 桌面/CI，电梯设备模拟、整车实时物理和手动场景。不改实车或 REPLAY。

| 需求 | 验证命令或操作 | 预期和证据 |
| --- | --- | --- |
| 基线 | 同一 CI runner 类型下，原电梯目标测试与原 teleop 场景各独立运行，目标各 10 次；纳入已有三轮 CI 证据 | 每轮保留测试结果、失败原因及源日志，不宣称无证据的通过 |
| FR-001 | `./gradlew :test --tests '*ElevatorResetTest.bothSimulatedControllersSeeTheSharedBattery' --rerun`，目标 20 次独立运行 | 两电机有效新帧、9 V/12 V、0.05 V 都通过；记 HAL、实际频率和帧时间，测量等待分布 |
| FR-001 反例 | 隔离测试中给一台电机写入错误电压，或要求不可能到达的新帧时间；恢复实验改动 | 错误读数、旧帧不会通过，不提交故障注入 |
| FR-002 | `./gradlew simAcceptance -Pscenario=teleop -Dfrc.sim.vision.streams=false`，同 seed 目标 20 次独立运行，不启用重试 | 零丢时、零溢出，全部功能检查通过；记录物理回调、读取耗时和求解，保留失败 |
| FR-003 | 若批准有限重试，用独立测试样本检查首次时钟证据无效、连续无效、普通业务失败 | 仅第一类可重跑一次，连续无效、业务失败保持红灯，原始报告保留 |
| 回归 | `./gradlew :simulation:check`；`./gradlew build simChecks`；上述 teleop 命令 | 至少三次独立完整 CI 不靠兜底重试通过，保留每次运行链接 |

若本地网络无法准备依赖，用 GitHub CI 的临时验证任务采样，不扩大最终交付范围。实际完成次数与未执行项如实写入 spec；不伪装云本地通过。必要整车图文证据按 [验收操作](../../docs/guidance/acceptance.md) 提供，缺口直说。

暂不验证：实车、macOS、Windows、物理模型变更。不在本次任务范围。

## 执行结果

详见 [spec 结果](spec.md#5-最终结果)。电梯有效配对：基线10/10、候选20/20，两个反例按预期失败；常规整车基线19/20、关视频候选38/40，不能证明已根治。独立 runner、预编译、单 worker 和关流组合20/20；三次完整 CI 成功，另一次额外设频版本失败。正式保留组合，且原 Build and test 必须反映整车结果。最终提交 CI 待运行，不使用重试作为通过依据。
