# 测试计划

范围：macOS 上的标准构建、普通单元测试、SIM 和 AdvantageKit 原生 REPLAY。实车未装配，不在本次范围。

| 编号 | 需求 | 场景或边界 | 命令或操作 | 预期结果 |
| --- | --- | --- | --- | --- |
| T1 | FR-001、FR-002、FR-005、FR-011 | 依赖与残留 | 在 `src` 中搜索 `org.wpilib.command2`、`SubsystemBase`、`TeleopSuperstructureCommand`、`CoralStageMachine`；检查 `vendordeps` | 都没有命中；`vendordeps` 里只有 `CommandsV3.json` |
| T1 | 同上 | 标准构建 | `./gradlew spotlessApply build` | 成功，JUnit 结果没有失败 |
| T2 | FR-002 | 仿真边界 | 审读 `ArmIOSim`、`IntakeIOSim`、`ElevatorIOSim` 的继承关系 | 都继承真实 IO，只模拟物理 |
| T3 | FR-003 到 FR-008 | 根图行为 | 迁移后的 `SuperstructureTest`，用真实调度器驱动根图 | 37 个原有场景全部通过 |
| T3 | FR-004 | 转移对照表 | 逐行核对 plan 的对照表与测试场景 | 每一行都有场景覆盖，缺少的补上 |
| T3 | FR-005 | 请求类按键 | X 和方向键在 Idle 中、在动作中的场景 | 与迁移前一致 |
| T3 | FR-007 | 故障恢复 | 故障后进入 Idle 时请求键仍被按住 | 下一个周期能触发对应的入口转移 |
| T3 | FR-008 | 状态交接 | 仿真时间逐周期检查电梯和手臂的目标 | 交接前后目标连续，没有零输出的周期 |
| T4 | FR-006、FR-007、FR-011 | 仿真 | 远场 L4 得分；近 reef 的 L3 得分并等待退远；准备中取消；动作中禁用再使能 | 状态序列与迁移前的日志一致；下压到位后 0.5 秒内确认无料；机构按键与 README 键位表一致 |
| T5 | FR-009 | 回放 | 对 T4 的源日志执行 `AKIT_LOG_PATH=<源日志> ./gradlew run`，比较 `/RealOutputs` 与 `/ReplayOutputs` | `Superstructure/*`、机构请求和 `Scheduler/*` 的同名字段一致 |
| T6 | FR-010 | 道具计算 | `HeldGamePiecesTest`：六个时机、挂点随角度变化、无道具时为空数组 | 符合 spec 3.7 |
| T7 | FR-010 | 仿真与显示 | 在 T4 的仿真中读取 `GamePieces/Coral` 和 `GamePieces/Algae`；在 AdvantageScope 中用 2025 场地查看 | 取料后出现，转运后换挂点，得分后消失；保存截图 |
| — | FR-012 | 文档 | 审读 README、ARCHITECTURE、AGENTS 和 `docs/reference` 中的相关段落 | 描述与代码一致，链接有效 |

说明：

- 迁移后的 `SuperstructureTest` 沿用 `main` 的驱动方式：真实调度器、`SimHooks.stepTiming` 和 `DriverStationSim`。
- 原有场景中有 3 个直接使用分支的电梯仿真 IO。电梯换成 `main` 的实现后，这 3 个场景改为针对新的电梯仿真 IO。
- T4 的仿真场景沿用现有的键盘输入脚本，它读取的日志键不变。

未验证项：

- 实车：机构未装配，不验证真实硬件上的时序和电流。
- 其他操作系统：只在 macOS 上运行。
