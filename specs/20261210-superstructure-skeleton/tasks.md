# 实施任务

按 plan 第 8 节的顺序实施。

- [x] FR-002：三个机构加“到位”查询，容差放进各自的 Config；加运动计时的三个方法，时限放进 Config；手臂和 intake 加“持有物料”“物料离开”“送料超时”三项查询。为它们补单元测试。
- [x] FR-002：宿主类改为调用机构的查询，并提供这一步的目标和机构是否被限制；删除 `StageTiming` 和 `MaterialConfirmation`。跑全部测试，用源日志回放对照。
- [x] FR-001：`StageTargetResolver`、`MotionConstrainer`、`ArmElevatorTables` 合并为 `MechanismKinematics`；`ReefStrategy` 的几何计算移到 `field/ReefGeometry`；`SelectionState` 和 `HeldPiece` 合并为 `GameContext`；数值集中到 `SuperstructureConstants`。
- [x] FR-002、FR-003：把 reef 的锁定、切换手臂侧、出料时机移出宿主类；跨状态的条件由流程登记一次（r5，原计划为逐状态的三项声明）；取消 `CoordinatorGraph`；`ActionKey` 并入 `Superstructure`。
- [x] FR-003：按 plan 第 5、6 节重排两个流程文件，状态表增加“出料时机”。
- [x] 改调用方：`RobotContainer`、`ControlBindings`、`MaterialSimulation`、`HeldGamePieces`。
- [x] 迁移测试：合并 `MotionConstrainerTest` 和 `StageTargetResolverTest`，`ReefStrategyTest` 改为 `ReefGeometryTest`，`SuperstructureTest` 只改类名和类型的引用，断言不变。
- [x] FR-005：新增 `docs/reference/templates/StateTable.java.template` 和 `Flow.java.template`；更新 `Mechanism.java.template`，让它和实际代码一致；新增 `superstructure/AGENTS.md` 和 `docs/reference/superstructure-template.md`，写明必选和可选的组件表、每个角色的数量以及新增文件的约束；同步根 `AGENTS.md`、`README`、`ARCHITECTURE`、机构模板说明和 Commands v3 架构文档。
- [x] 完成 test-plan 的验证，逐项记录实际结果。
- [x] 核对最终 diff，写 report，交用户 review。
- [ ] 本任务验收后，再进行 intake 有料后自动转运的调整。
