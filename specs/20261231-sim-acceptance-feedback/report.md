# 验收结果

基线 `7907ccc`，独立分支 `codex/sim-acceptance-feedback`，macOS arm64、JDK 25.0.4.1、Gradle 9.4.1。验收含判读和记录累计约 4 分 35 秒。改动待 review。

## 电梯能否发现标定错误

原实验中卷筒实际半径小 5%，反馈符合目标，实际差约 5.4 cm，旧验收通过。原先两条 Simulation 日志也来自同一反馈。现在 PhoenixElevator 从 ElevatorSim 取样，PhysicsLoop 在初始化及推进后保存不可变读数，WorldLog 随批次发布。控制仍只用原输入。

- `elevator`（7ba56dd8）通过。复位真值 0，上位 1.1009 m，下位 0.2010 m，反馈连续稳定 0.210、0.200 s。
- 仅临时将 MotorWiring 的模型半径与每卷筒转实际行程乘 0.95，控制侧不变。同一 `elevator`（d733eb09）在 1345008.595 s 已报请求成功，目标 1.100 m，反馈 1.1011 m，模型 1.0461 m，速度 0.0011 m/s。验收按原 0.020 m 容差明确报“模型高度超差”，反例符合预期。已恢复并检查 MotorWiring 无差异。
- 默认装配仍共用标称机械参数。只有模型与控制之间实际存在偏差时才可能检出。若两边同时采用同一个错误半径，仍需独立尺量。

## 自动练习能否排查失败

- 训练场 `pathfind-cycle`（5c8ceb59）通过。放行前稳定 0.1003 s，交还后真值最大位置误差 4.5 mm、航向误差 0.006°。上下位真值为 1.1009、0.2009 m。
- `pathfind-reject`（7f225782）联盟未知时保持停车，Pathfinding 记录 FAULT 和 NOT_PERMITTED。2025 场地 `pathfind-cycle`（c7a146a4）未调度导航，PracticeCycle 单独记录 NOT_PERMITTED，Pathfinding/Reason 为空。两项均通过。
- 在原拒绝分支写原因，未调度导航的联动练习保留在 RESET 阶段。位置、航向、线速度和角速度用 JUnit 分别报告。单点用实际落点，多点用末点。未人为制造每种超差或超时。

## 复查入口与范围

运行 `./gradlew --offline --max-workers=3 --build-cache spotlessApply build :simChecks :compileSimtestJava -PtestTier=required -Pspecial=mechanism,course --continue`。主工程 258、物理库 26、模拟驾驶站 8 项通过。简化日志后复跑 Spotless、编译和 PathfindToPoseTest、FollowPathTest 共 22 项通过，未重复全量构建。整车使用 `./gradlew --offline --max-workers=3 --build-cache simAcceptance -Pworld=practice -Pscenario=场景名 -Dfrc.sim.vision.streams=false`，年度场地检查用 `-Pworld=2025`。编号为本机验收目录的短前缀。

从[验收场景](../../docs/reference/verification-scenarios.md#电梯复位)可找到[真值与反馈](../../docs/reference/logging.md#机构请求与反馈)。[图表](../../dashboards/advantagescope/README.md#命令行观测)区分二者，组件显示仍取反馈。实车、旧版日志与回放重算不能用这条新真值作独立证据。未运行 REPLAY、实车或其他平台，无部署。
