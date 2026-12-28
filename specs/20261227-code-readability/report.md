# 寻路命令从启动到停车

## r26 一趟只在终点停车

**一趟生成一条完整轨迹，原有三桩和单点行为在相同输入下保持一致。** [r26 代码](https://github.com/yuhao1118/frc-2027/commit/7aad5c2ade745b7fd7b76f6dfb7dc9efb73bd47f)的 [Linux CI](https://github.com/yuhao1118/frc-2027/actions/runs/52342537463) 三项首跑通过。新跑三桩完成 16 门、6.0027 圈。7 份 r25 输入的 23,771 条共同控制记录与 216 个调度事件逐项一致。保留[上轮 21 场整车与 22 份回放](#r25-集中验收)，没有重复整套矩阵。PR 保持草稿，未合入主线，未操作实车。

[多点命令](../../src/main/java/frc/robot/commands/drive/PathfindThroughPoses.java)只提交一次完整门序，等待一次轨迹，然后用一个跟随器依次过门并在终点停稳。删去外层续段循环、已过门数偏移和停车编号。生产 Java 净减 35 行，测试 Java 净减 27 行。

[规划器](../../src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java)仍逐门向原生后台提交搜索。每拍最多接一门，接齐所有门的下一拍一次建轨，多圈轮速预检后再让一拍。等路上限 1 s，整趟上限 14 s。普通门和指定朝向的经过门保留原约束。

[部署文件](../../src/main/deploy/choreo/practice-three-post.traj)的 16 点中只有 `last` 启用了 `StopPoint`。[解析器](../../src/main/java/frc/robot/pathplanning/input/ChoreoWaypoints.java)拒绝中途停车，记录 `Pathfinding/InvalidTask` 并交付空门序，启动检查拒绝出发。需要中途停车等机构时，见 [OpMode 串联两趟的做法](examples/GateEvents.md#交付顺序)。

### 新跑的三桩

macOS，Temurin 25，练习场，蓝方，种子 6766，KpXy 和 KpHeading 均为 5。执行 `./gradlew --offline --max-workers=1 :simAcceptance -Pscenario=pathfind-three-post -Pworld=practice -Dfrc.sim.vision.streams=false --no-build-cache`。唯一一次运行 `6ccc3560` 通过驾驶输入、JUnit 和 Gradle 检查。

![三桩完整轨迹和第 10 门之后的车体真值](assets/r26-route.png)

图 1　AdvantageScope，日志 +11.910 s。青线为完整轨迹，车体真值为 (2.875, 5.553) m，已过第 10 门。启动后 262.883 ms 交付轨迹，273.212 ms 首次发速。最大跟随误差 0.0956 m，真值最小净距 0.1535 m。等路期间交还调度。启动拍整车耗时 32.681 ms，是本趟 1,227 拍中唯一超过 10 ms 的一拍。

![门号依次从 1 到 16，终点同拍 SUCCESS 和 Idle](assets/r26-gates.png)

图 2　日志 +16.154 s。第 16 门、`SUCCESS` 和 `Idle` 同拍出现。门序逐项检查为 1 至 16，只有一条 127 点轨迹。命令历时 12.284 s，末端连续持稳 100.506 ms。停车观察期间最大真值位置误差 0.0121 m、角误差 0.968°。

### 同一输入下的对照

真值取各自源日志中命令启动和退出拍的车体中心，单位 m。净距为整段车体最小净距，圈数由真值航向跨 ±π 展开。重算检验控制输出，不重新生成物理世界。前五行来自三份 r25 日志与一次新跑，其中重启前后分列。

| 三桩输入 | 起点 → 退出位置 | 门号 | 累计圈数 | 净距（m） |
| --- | --- | --- | --- | --- |
| 默认 ea11b428 | (1.2000, 4.0000) → (5.9897, 3.9936) | 1–16 | 6.0030 | 0.1310 |
| 5.5 / 4.5，6d08b044 | (1.2000, 4.0000) → (5.9930, 3.9977) | 1–16 | 6.0019 | 0.0983 |
| 取消 837181ea | (1.2000, 4.0000) → (1.9159, 3.9504) | 1–8 | 3.0426 | 0.1562，含滑行 |
| 归位重启 837181ea | (1.2030, 3.9992) → (5.9900, 3.9939) | 1–16 | 6.0016 | 0.1289 |
| r26 新跑 6ccc3560 | (1.2000, 4.0000) → (5.9893, 3.9942) | 1–16 | 6.0027 | 0.1535 |

每次启动各交付一条 127 点轨迹。第 8 门取消当拍仍为 `CANCELLED / Idle`，随后惯性滑行 0.5167 m。手动归位后第二次启动独立建轨，首个通知为第 1 门。另对照 `1e2378d0` 中的七次单点退出，松键、接管、锁轮、断连、禁用与模式交接的时间及底盘请求一致。

| 单点输入 | 起点 → 退出位置（m） | 最小净距（m） | 退出 |
| --- | --- | --- | --- |
| Auto 7c1c8863 | (5, 4) → (15.2038, 4.0111) | 0.6400 | SUCCESS / Idle |
| Back f2983ba4 | (5, 4) → (15.2025, 4.0094) | 0.6337 | SUCCESS / Idle |
| Auto 5.5 / 4.5，4e5e6a81 | (5, 4) → (15.2029, 4.0097) | 0.6488 | SUCCESS / Idle |

**对照范围。** 复制七份源日志并核对文件内容，保留两版各自的回放。分别用 `AKIT_LOG_PATH=源日志绝对路径 ./gradlew --offline --max-workers=1 run -Pworld=practice` 和 `scripts/wpilog_query.py replay-compare` 重算、比较。再按时间戳与原始值逐项比较两版的 `Pathfinding/*`、`Assist/*`、`Drive/Request` 和 `Drive/RequestedVelocity`，包括候选、整条轨迹、采用的增益和通过的门号。事件按时间戳、数组顺序与 JSON 内容比较。

- 七份旧输入共比较 847 对输出，834 对原始一致，7 对 Console、6 对事件原始字符串有差异。两版重算的上述控制记录和解析事件一致。
- 新跑同版回放共 121 对输出，119 对原始一致，差异仍为 Console 和事件字符串。4,834 条共同控制记录与 14 个事件一致。八份合计 28,605 条记录、230 个事件。
- 每份有 219 个单侧字段，含仿真和诊断信息。寻路单侧字段只有本机路径 `MapFile`。每份回放都比源日志少最末一个 `/Timestamp`，发生在退出之后，该拍没有寻路、驾驶请求或事件更新。七份旧输入在两版重算时的时间序列完全相同。原始日志与逐项对照留在本机，截图随报告提交。
- [Linux 构建记录](https://github.com/yuhao1118/frc-2027/actions/runs/52342537463/job/161889335913)核对了启用中途 StopPoint 时拒绝整条任务、接齐门后一次建轨、连续过门、同拍取消优先、实际门事件与机构根图联动。电梯复位后位置控制也通过。代码版 CI 通过仍需留意 [r25 的 215 ms 仿真丢时和两次电梯初始化断连](#linux-首跑的两处异常)。底层原因未确定，未改断言、厂商配置或安全保护。

### 最终目录和行数

**r26 对照 [r25 报告版](https://github.com/yuhao1118/frc-2027/commit/8ea81ba634b8982000360507834e3fb8706fd18c)**，30 个文件，+289/−204 行，包含 2 张新截图。生产 Java 8 个文件，+65/−100 行，测试 Java 5 个文件，+36/−63 行。两者合计净减 62 行。

**整个 PR 对照基线 `a7a0a66`**，387 个文件，+15,555/−16,695 行。其中机器人生产 Java 100 个文件，+4,260/−6,000 行。全 PR 的统计包括早期仿真、底盘、脚本、文档和资产调整。增减取 Git 默认重命名检测的 `diff --numstat`，图片计文件数，行数含注释和空行。

机器人根包仅有 `Constants.java`、`Main.java`、`Robot.java` 和 `RobotContainer.java`。相关生产目录如下。括号内为文件总行数。

```text
src/main/java/frc/robot/
  field/
    FieldConstants.java (12)
  controls/
    ControlBindings.java (153)
  opmode/auto/
    PracticeNavigateToGoalOpMode.java (54)
    PracticeThreePostOpMode.java (86)
  commands/drive/
    DirectDriveToPose.java (173)
    PathfindToPose.java (150)
    PathfindThroughPoses.java (172)
    DriveCommands.java (111)
  pathplanning/input/
    ChoreoWaypoints.java (198)
    NavigationGrid.java (36)
    TrajectoryConfig.java (80)
  pathplanning/planner/
    GatePathBuilder.java (236)
    GridSearch.java (239)
    RoutePlanner.java (220)
    TrajectoryGenerator.java (243)
    TrajectorySegment.java (165)
  pathplanning/follower/
    GatedTrajectoryFollower.java (161)
    PoseController.java (159)
  pathplanning/execution/
    ExecutionLog.java (92)
    MotionChecks.java (139)
```

<details>
<summary>r26 逐文件增减与职责</summary>

M 表示修改，A 表示新增。表内省去 `src/main/java/frc/robot/`、`src/test/java/frc/robot/` 或 `specs/20261227-code-readability/` 前缀。

| 变更 | 文件 | 新增 | 删除 | 最终行数 | 作用 |
| --- | --- | ---: | ---: | ---: | --- |
| M | `ARCHITECTURE.md` | 2 | 2 | 154 | 架构与协程分工 |
| M | `docs/guidance/code-style.md` | 1 | 1 | 103 | 更新等路示例 |
| M | `docs/reference/verification-scenarios.md` | 2 | 2 | 252 | 连续过门判据 |
| A | `assets/r26-gates.png` | — | — | — | 终点停车截图 |
| A | `assets/r26-route.png` | — | — | — | 三桩路线截图 |
| M | `examples/GateEvents.md` | 4 | 4 | 51 | 过门与机构时序 |
| M | `examples/MotionChecks.md` | 1 | 1 | 13 | 起步前查全门序 |
| M | `examples/PathfindToPose.md` | 3 | 3 | 47 | 单趟跟随示例 |
| M | `examples/RoutePlanner.md` | 3 | 3 | 23 | 全程建轨示例 |
| M | `examples/TunableDouble.md` | 1 | 1 | 14 | 每趟调参 |
| M | `plan.md` | 10 | 6 | 479 | 实施方案 |
| M | `report.md` | 131 | 0 | 1409 | 结果与证据 |
| M | `spec.md` | 12 | 9 | 198 | 范围和批准记录 |
| M | `tasks.md` | 5 | 0 | 156 | 完成状态 |
| M | `test-plan.md` | 7 | 3 | 222 | 定向复验 |
| M | `src/main/deploy/README.md` | 1 | 1 | 49 | 编辑器约束 |
| M | `commands/drive/PathfindThroughPoses.java` | 24 | 38 | 172 | 单次提交和跟随 |
| M | `commands/drive/PathfindToPose.java` | 1 | 1 | 150 | 等路计时 |
| M | `pathplanning/AGENTS.md` | 5 | 5 | 40 | 模块职责 |
| M | `pathplanning/execution/MotionChecks.java` | 4 | 5 | 139 | 每趟时限 |
| M | `pathplanning/input/ChoreoWaypoints.java` | 13 | 17 | 198 | 拒绝中间停车约束 |
| M | `pathplanning/planner/GatePathBuilder.java` | 13 | 21 | 236 | 删除门号偏移 |
| M | `pathplanning/planner/RoutePlanner.java` | 7 | 11 | 220 | 全门序搜索 |
| M | `pathplanning/planner/TrajectoryGenerator.java` | 2 | 2 | 243 | 全程定时 |
| M | `pathplanning/planner/TrajectorySegment.java` | 1 | 5 | 165 | 移除停车编号 |
| M | `RobotContainerTest.java` | 1 | 1 | 1124 | 根图动作调用 |
| M | `commands/drive/PathfindToPoseTest.java` | 10 | 12 | 412 | 连续过门通知 |
| M | `opmode/auto/PracticeThreePostOpModeTest.java` | 2 | 2 | 166 | 三桩入口 |
| M | `pathplanning/input/ChoreoWaypointsTest.java` | 4 | 2 | 102 | 中停反例 |
| M | `pathplanning/planner/RoutePlannerTest.java` | 19 | 46 | 598 | 单轨迹和区间限速 |

</details>

## r25 集中验收

**[本轮代码](https://github.com/yuhao1118/frc-2027/commit/73d6231740c4ff62c1a6612405370dded2bd3005)通过本地 21 场整车验收，Linux 同一提交复验通过。** 首跑的两处故障都发生在没有执行寻路推进的链路上。未改控制代码、断言或 CI。仍有整车周期超过 10 ms，不能据此保证实车调度时间。下表编号取源日志目录的末 8 位。

### 单点与多点何时开始跟随

| 练习场入口 | KpXy / KpHeading | 轨迹交付 / 首次发速（启动后 ms） | 命令用时（s） | 真值最小净距（m） | 结果 |
| --- | --- | --- | --- | --- | --- |
| Auto · 7c1c8863 | 5 / 5 | 47.315 / 47.315 | 4.705 | 0.6400 | 到位 |
| Back · f2983ba4 | 5 / 5 | 19.669 / 19.669 | 4.486 | 0.6337 | 到位 |
| Auto · 4e5e6a81 | 5.5 / 4.5 | 47.916 / 47.916 | 4.813 | 0.6488 | 到位 |
| 三桩 · ea11b428 | 5 / 5 | 261.619 / 271.959 | 12.812 | 0.1310 | 16 门，6.0030 圈 |
| 三桩 · 6d08b044 | 5.5 / 4.5 | 283.434 / 292.910 | 13.084 | 0.0983 | 16 门，6.0019 圈 |

两次非默认试验各在启动前经 NT4 将 `/Tunables/Pathfinding/KpXy` 和 `KpHeading` 从 5 改为 5.5 和 4.5，核实写入、控制器采用值及回放。全车最长周期为非默认三桩启动时的 31.955 ms。轨迹交付耗时包括异步等待，其间底盘停车并让出调度。

![非默认单点沿青色路线从障碍南侧绕行](assets/r25-single.png)

图 1　4e5e6a81，日志 +5.373 s。青线为已生成的轨迹，车体表示物理真值。此次单点收到有效候选的当拍就交付并发速，停车观察期间最大真值位置误差 0.0101 m。

![非默认三桩在第十门后继续绕桩](assets/r25-three.png)

图 2　6d08b044，日志 +11.960 s，已过第 10 门。两次三桩分别在最后一条候选后 9.613 和 10.453 ms 建轨，下一拍开始发速。圈数由完整日志的真值航向累计。非默认一趟的最小净距比默认少 0.0327 m，仅作试调验证。

### 取消和重启

![驾驶站停用当拍，第八门、退出、取消、底盘 Idle 同行](assets/r25-stopped.png)

图 3　837181ea，日志 +9.869 s。第 8 门后驾驶站停用，当拍 `CANCELLED / Idle`。禁用后车体滑行 0.5167 m。手动归位重新启动，从首门通过 16 门，6.0016 圈，最小净距 0.1289 m。

1e2378d0 覆盖松键、摇杆接管、重新按下再松开、锁轮、断连、手动禁用和自动禁用。两次松键由默认驾驶接手并请求零速，锁轮切为 `Brake`，其余退出拍为 `Idle`。非速度模式下保留的上次速度字段不代表当前输出。另由[已有调度测试](../../src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java)核实同拍收到候选和取消时先停车，重新启动不会取走上次候选。

### 四张地图的实际入口

每张地图各运行菜单、Auto、Back 和三桩一次。练习场默认三项与上表为同一批样本。下表单点时间为从命令启动到结束。

| 场地 | 菜单 | 单点 Auto | 单点 Back | 三桩 |
| --- | --- | --- | --- | --- |
| practice | 6f120ed9 通过 | 7c1c8863，4.705 s | f2983ba4，4.486 s | ea11b428，完成 |
| 2024 | b3dfc817 通过 | 3ba28187，5.301 s | af565a36，5.285 s | 541d9645，门 1、4、5、9、12、13 禁行 |
| 2025 | 2b6013de 通过 | e90bae4f，5.153 s | 835635ac，4.956 s | 5540b6b3，门 4、5、12、13 禁行 |
| 2026 | cfc86161 通过 | 24683117，终点禁行 | 2ad8cf29，终点禁行 | 393c7259，门 4、5、12、13 禁行 |

2026 终点 (15.2, 4.0) 和表中禁行门均在首次搜索前拒绝。两条 2026 单点记录均无候选或轨迹，退出拍为 `FAULT / Idle`。另测普通手动驾驶 8d42638b，通过横向辅助、接管、重按和断连。

### Linux 首跑的两处异常

[首跑](https://github.com/yuhao1118/frc-2027/actions/runs/52339033120/attempts/1)用的合并候选 `456a003` 与 `73d6231` 的 Git 文件树相同。两个独立 runner 各失败一项，第三项只汇总前两项。保持原代码和断言，[同一工作流仅复验一次](https://github.com/yuhao1118/frc-2027/actions/runs/52339033120/attempts/2)，三项通过。两次记录都保留。

**[Teleop](https://github.com/yuhao1118/frc-2027/actions/runs/52339033120/job/161877277784) 的物理丢时确实发生了。** 首跑 `d1d2b110ad16` 的调度事件只有手动驾驶和横向辅助等命令。两种寻路都没有启动，输入点列始终为空。控制台记录 `simulationPeriodic()` 用时 229.752 ms，`robotPeriodic()` 用时 0.948 ms，并有 Phoenix 里程计线程 `WaitForAll` 报错。原始 WPILOG 给出以下顺序。

| 日志时间（s） | 观测和响应 |
| --- | --- |
| 65.766875 | `Align/LATERAL` 开始，精定位有效 |
| 65.786873 | 整车周期耗时 231.553 ms，GC 计时为 0 |
| 66.018577 | 物理快照统计的设备读取阶段峰值 234.436 ms，求解峰值 0.426 ms。精定位失效，辅助记 `FAULT`，底盘切到 `Idle` |
| 66.028709 | [物理回调](../../simulation/robots/combat-a/java/combata/world/PhysicsLoop.java)间隔峰值 235.014 ms。[StepClock](../../simulation/core/src/main/java/org/frcsim/physics/StepClock.java) 每批最多执行 20 个 1 ms 子步，累计丢时从 0 增至 215 ms，触发 [ArenaChecks](../../src/simtest/java/frc/robot/drive/ArenaChecks.java) 第 67 行 |

**[电梯](https://github.com/yuhao1118/frc-2027/actions/runs/52339033120/job/161877278318) 在初始化时发生模拟设备通信错误。** [测试](../../src/test/java/frc/robot/subsystems/elevator/ElevatorResetTest.java) 第 354 行直接创建 ElevatorIOSim。Talon FX 13 在 [ElevatorIOPhoenix](../../src/main/java/frc/robot/subsystems/elevator/ElevatorIOPhoenix.java) 第 55 行应用主电机配置时报 `-1003`。配置失败会令 `configured` 为假，输入报告未连接。JUnit XML 记录用例耗时 0.375 s，第 370 行捕获 `DISCONNECTED`，此时还没走到 11 s 到位断言。这个测试没有装配寻路器。

两条链都没有执行本轮的规划推进逻辑。Teleop 的采集入口仍按原顺序短路，空闲时不访问搜索器。现有证据支持保留故障停车和丢时断言。没有足够信息把底层延迟归因于某个设备、驱动或宿主机负载，也无法由复验通过推断它永不再现。

**后续复现。** 仅更新文档和截图的 `8ea81ba` 再次触发 [Linux CI](https://github.com/yuhao1118/frc-2027/actions/runs/52341657675)。Teleop 通过。Build 的 305 项中又有同一电梯用例失败，Talon FX 13、14 应用配置均报 `-1003`，JUnit XML 记录 1.306 s 时第 370 行 `DISCONNECTED`。这说明模拟设备初始化故障会复发。未重跑这次文档提交，未更改电梯或放宽断言。

### 同版重算与复现

- 本地 21 份原始输入重算 2,497 对输出。2,457 对逐项一致，21 对 Console 和 19 对 Scheduler/Events 原始字符串有差异。解析后 428 个事件的时间戳、数组顺序和内容全部相同。
- 另重算首跑 Linux Teleop 工件。113 对中 110 对一致，22 个事件解析后一致。除上述两类字符串外，源端 `AlertGroups/Power/errors` 记录 Talon FX 13 限流读回超时，回放为空。按[日志契约](../../docs/reference/logging.md#启动限流故障)，回放不创建设备告警，源与重算的 `RobotState/Health/Issues` 都在 64.591120 s 记录 `ELEVATOR_LIMIT_READ_FAILED/LEADER/RxTimeout`。回放不重新运行物理世界。
- 全部 22 份逐条比对 `Pathfinding/*`、`Assist/*`、`Drive/Request` 和 `Drive/RequestedVelocity` 的 32,530 条共同输出，时间戳和原始值均一致。唯一单侧寻路字段为本机路径 `MapFile`。通用比较每份另有 219 个单侧字段（含仿真真值、日志诊断等），未计入配对数。
- macOS、Temurin 25，`./gradlew --offline --max-workers=3 build :simChecks -PtestTier=withSpecial simtestClasses :simulation:buildPhysics --continue`。Spotless 通过，机器人 305、仿真库 52、驾驶输入 8，零失败零跳过。驾驶输入复用 Gradle 最新结果，未另跑两项 advisory。
- 整车逐场执行 `./gradlew --offline --max-workers=1 :simAcceptance -Pscenario=pathfind-auto -Pworld=practice -Dfrc.sim.vision.streams=false --no-build-cache`。四图各选 `pathfind-menu`、`pathfind-auto`、`pathfind-teleop`、`pathfind-three-post`。另跑练习场 `teleop`、`restart`、`pathfind-cancel -Dfrc.sim.pose=5,4,0` 和非默认两场。蓝方、种子 6766，场景默认起点，取消按上述坐标。全部首次通过输入会话、JUnit 与 Gradle 判定。
- 逐份执行 `AKIT_LOG_PATH=源日志绝对路径 ./gradlew --offline --max-workers=1 run -Pworld=对应场地`，用 `scripts/wpilog_query.py replay-compare` 检查回放文件。原始 WPILOG 和 CI 工件在本机保留，未入库。以上三张 AdvantageScope 截图随报告提交。未部署、未操作实车、未合入主线。

## r25 采集路径与交付轨迹

**[原生搜索](research.md#本队-2025-的初始化能拿到什么)给出一条候选后，底盘何时能跟随？** 单点还要验形，多点要接到停车门。以前用 `poll` 同时表示等输入、继续搜索和建轨，成功再拆 `Ready`。现在由[命令](../../src/main/java/frc/robot/commands/drive/DriveCommands.java)在安全检查通过后推进一次，直接取回轨迹。

```java
var result = planner.advancePlanning(state.getPose(), state.getVelocity());

if (result instanceof TrajectorySegment trajectory) {
  return trajectory;
}
if (result == PlanningStatus.FAILED) {
  recordExit("FAULT");
  return null;
}
```

- `startPathSearch` 提交单点或第一道未过的门。`awaitTrajectory` 停车并让出调度，取消仍由命令退出时停车、清理搜索。
- [调度前](../../src/main/java/frc/robot/RobotContainer.java)每拍调用 `readPathInputs`。[GridSearch](../../src/main/java/frc/robot/pathplanning/planner/GridSearch.java) 在线用 `isNewPathAvailable` 和 `getCurrentPath` 读取原始点列。回放沿用 `Pathfinding/Inputs`。
- [advancePlanning](../../src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) 单点验形成功当拍建轨。多点每拍最多接一门，继续时立即提交下一门，接好停车门后下一拍按实测位姿建轨。这一拍可以没有新点列，因而不能用“有新路径”作为推进规划的前提。`IN_PROGRESS` 继续等待。没有增加缓存或新的状态机。

编译后用户已确认结构，集中验收见文首。下面保留旧版本的代码和验证记录。

## r24 启动和接管

**两个 Auto 传动态许可，单点分别指定来源和接管信号。** `canRunPractice` 每次调用才检查蓝方和 FMS。[单点 Auto](../../src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java) 明确传 `"AUTONOMOUS"` 和 `() -> false`。[Back](../../src/main/java/frc/robot/controls/ControlBindings.java) 传 `"TELEOP"` 和 `controls::manualOverride`。删除以空值推断来源和两处接管判空。

[单点启动](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) 先读取本趟控制器参数，再按原顺序短路。多点也由[三桩入口](../../src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 传入 `"AUTONOMOUS"`，没有手柄接管。两者都只记录一次启动结论，失败立即返回，由 `onExit` 停车。

```java
boolean controllerReady = controller.start();
boolean canDrive =
    controllerReady
        && !manualOverride.getAsBoolean()
        && DriveCommands.canNavigate(state, permitted);
boolean ready = canDrive && checks.canStart(state.getPose(), state.getVelocity(), target);
log.recordStart(ready);

if (!ready) {
  return;
}
```

复查 r23 改过的 Java 和全部调用处。直接对位也把有副作用的 `controller.start()` 独立成行。保留同类的容差组合、可选门和搜索状态判断。`command.log` 的外部调用只预览和清预览。收起它需要两个命令各增两个转发方法，未改。以下 r23 段落的构造参数和截图保留当时版本。

**定向验收。** 40 项通过，覆盖容器绑定、驾驶辅助和寻路调度。复用 r23 的单点 Auto、Back、三桩、取消、拒动、菜单、2026 禁行终点及直接对位八份输入。逐项比较 `Pathfinding/*`、`Assist/*`、`Drive/Request` 与 `Drive/RequestedVelocity`，10,492 条共同记录的时间戳和原始值一致。仅在线记录的本地路径 `MapFile` 在回放中不存在。菜单预览没有写入 Ready。246 个调度事件按时间戳、顺序和解析内容一致，控制台与部分事件原始字符串有差异。补齐多点来源后，主程序、测试和场景重新编译，Spotless 通过。仅另复核三桩与菜单两份回放，来源均为 `AUTONOMOUS`，26 个调度事件一致。未重跑四图整套仿真，未操作实车。

## r23 等路、调参和装配

2026-12-29 · r23 · [PR #32](https://github.com/yuhao1118/frc-2027/pull/32) · [本轮要求](spec.md#本轮目标和验收) · [原生源码](research.md#本队-2025-的初始化能拿到什么) · [逐文件增减](#r23-逐文件增减) · [r22 九项走读](#九项代码走读)

**两个命令启动时提交路径请求，等路只写在一处。** 三种命令共用两项原生 Tunable，菜单切换保留当前值。根包的 `PathfindingAssembly.java` 已删除。没有新增 Java 文件或永久场景。

练习场默认三桩 **16 门、6.0017 圈**，非默认增益 **16 门、6.0026 圈**。四张图的 Auto、Back、三桩、菜单共 16 个组合通过。两次首跑异常和复跑结果[一并保留](#首次异常和复跑)。

![三桩使用非默认增益，青线为本次规划轨迹](assets/r23-six.png)

## 调用前后

### 谁在等路

[上一版单点](https://github.com/yuhao1118/frc-2027/blob/6232c6b9e7a23f32ac63b7d7bdf8da83951e4a19/src/main/java/frc/robot/commands/drive/PathfindToPose.java#L71-L95)和多点 `awaitSegment` 都有这段循环。

```java
do {
  robot.drive().stop();
  cycle.yield();

  if (!checkMotion(waitUntil)) {
    return;
  }

  result = planner.poll(state.getPose(), state.getVelocity());
} while (result == Signal.WAITING);
```

现在读 [单点](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) 就能看到提交和取得本次轨迹的顺序。

```java
var start = state.getPose();
planner.start(start, target);
log.recordPlanning(start);
double waitUntil = checks.beginSegment(start, now, deadline);
var route =
    DriveCommands.awaitRoute(cycle, drive, state, planner, () -> checkMotion(waitUntil));

if (route == null) {
  return;
}
```

[多点](../../src/main/java/frc/robot/commands/drive/PathfindThroughPoses.java) 提交 `planner.start(start, waypoints, stoppedAt, checks::canTraverse)`，随后也是同一行等待。交付后先核对整趟预算，只有多圈再让出一拍。过门、续段和跟随留在多点命令。两个命令分别保留 `onExit` 停车和取消搜索。

[DriveCommands.awaitRoute](../../src/main/java/frc/robot/commands/drive/DriveCommands.java) 是生产代码中唯一的 `planner.poll` 调用处。等路时停车并让出调度。恢复后先查接管、急停、定位、许可和时限，才处理本拍输入。取消时调度器直接走退出路径。无效输入或建轨失败按原有规则等待下一候选或退出。每段最多等 1 s，整趟 14 s。

### 谁决定能不能出发

以前由 `new PathfindToPose(pathfinding, NAME, FieldConstants.GOAL, pathfinding::canRunPracticeAuto)` 传入整组对象。现在[练习 Auto](../../src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java) 直接给出运行条件，最后的 `null` 表示不接驾驶员接管信号。

```java
new PathfindToPose(
    container.drive(),
    container.poseState(),
    container.now(),
    container.planner(),
    NAME,
    FieldConstants.GOAL,
    () -> container.alliance().orElse(null) == Alliance.BLUE && !RobotState.isFMSAttached(),
    null);
```

- [三桩](../../src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 在自己的入口要求蓝方且未连 FMS，并传入桩位通行规则。[Back](../../src/main/java/frc/robot/controls/ControlBindings.java) 只要求蓝方，并传 `controls::manualOverride`。直接对位不依赖规划器。
- [RobotContainer](../../src/main/java/frc/robot/RobotContainer.java) 接入地图、底盘模型和运行模式，发布位姿后采集候选，关闭时清理资源。[RoutePlanner.create](../../src/main/java/frc/robot/pathplanning/planner/RoutePlanner.java) 只在在线且地图有效时取进程内唯一的 LocalADStar。规划和跟随用独立合成直线预热，不搜索、不发速。
- 扫描全部生产、测试、整车场景的旧引用，再逐项核查 `commands/drive` 和 `pathplanning` 的 22 个 Java 文件。原子命令与通用算法中没有联盟、FMS、特定场地、赛季或桩位判断。四阶段保留。上一轮全项目的长实参、条件、转发、门与建轨改动见[九项走读](#九项代码走读)。

### 谁持有调参

[上一版三桩](https://github.com/yuhao1118/frc-2027/blob/6232c6b9e7a23f32ac63b7d7bdf8da83951e4a19/src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java#L23-L50) 构造时调用 `command.controller.enableTuning("ThreePost")`，关闭时调用 `command.controller.close()`。现在关闭只执行 `command.log.clearPreview()`。OpMode 看不到控制器。

[PoseController](../../src/main/java/frc/robot/pathplanning/follower/PoseController.java) 的两个原生 `TunableDouble` 随整车注册与移除。`/Tunables/Pathfinding/KpXy` 和 `/Tunables/Pathfinding/KpHeading` 默认均为 5。每趟在 `start()` 取一次，非有限数或非正数拒绝启动。停车续段不重读，回放只恢复 `Pathfinding/Feedback`。首次计算才记录采用值，预览不动参数。

```java
if (!Logger.hasReplaySource()) {
  feedback.kpXy = XY.get();
  feedback.kpHeading = HEADING.get();
}
```

原生 `PPHolonomicDriveController` 合并三个轴的 PID 反馈和轨迹速度前馈。直接对位用静止参考，前馈自然为零。保留此前两项可调 P，前馈只叠加一次。标称制动和进度保持原值。直接对位新增非有限速度保护，极端输入溢出时退出停车。

## 启动和取消时序

[本队 2025 和当前依赖](research.md#本队-2025-的初始化能拿到什么) 都先创建命令并提交请求，随后在 `execute()` 查新路径、取候选和建轨。预热是独立请求。当前原生整条命令依赖 Commands v2，有近于 0.5 m 就结束的逻辑，也不处理本项目的门序、展开角和输入回放。

在练习图直接调用项目锁定的 LocalADStar，依次换 3 个单点起点并连接 16 道门。测量提交调用耗时，立即查询，再在独立实验进程中间隔约 1 ms 观察首个匹配两端的候选。**立即匹配 0/19，18 次超过 10 ms**。提交本身 0.162–6.512 ms，三个单点从提交到匹配为 24.85、11.28、5.46 ms，各门 11.06–16.68 ms。匹配端点还须验形和通行。主线程同步校验、建轨，不阻塞等待原生搜索。

以下为整车 SIM 实测，时间单位 ms。从调度初始化拍计到交付和首个速度请求。`FullCycleMS` 包括模式切换、设备和同拍其余工作。

| 练习场入口 | 启动拍 | 交付 | 首次发速 | 超 10 ms 拍数 / 总拍数 |
| --- | ---: | ---: | ---: | ---: |
| 默认单点 Auto | 25.684 | 45.767 | 45.767 | 2 / 437 |
| 默认 Back | 3.193 | 11.933 | 11.933 | 1 / 512 |
| 默认三桩 | 31.315 | 262.925 | 271.809 | 1 / 1295 |
| 5.5 与 4.5 单点 Auto | 25.825 | 37.125 | 37.125 | 2 / 487 |
| 5.5 与 4.5 三桩 | 31.759 | 273.457 | 282.869 | 1 / 1290 |

**仍有整车超周期。** 上一版练习场 Auto 和三桩启动拍分别为 25.468、32.876 ms。本轮 2026 Auto 未提交搜索，启动拍仍为 16.110 ms。以上是单次样本，不能据此推断搜索耗时或实车最坏响应。

![单点等路停车，交付当拍发速并采用 5.5 和 4.5](assets/r23-onestart.png)

另从驾驶站在三桩等路期间禁用。11 个等待拍全为 `Idle`，启动后 132.504 ms 观察到禁用，同拍 `INTERRUPT / CANCELLED / Idle`，退出拍整车耗时 3.081 ms，无轨迹交付或发速。该时间不包含实体按钮到驾驶站的数据链路。原生调度测试另查取消与候选同拍。标准取消场景复跑包含松开、摇杆接管、重按、锁轮、断连和模式切换，7 次退出拍为 1.707–3.092 ms，锁轮交给 `Brake`，默认驾驶接回时为零速。

![三桩仍在等路，禁用当拍退出，底盘从未发速](assets/r23-cancelled.png)

## 驾驶站和调参实测

四图的两项 Auto、Back、菜单均按实际部署入口运行。单点目标均为 (15.2, 4.0, 0°)。下表按 Auto / Back 排列，净距以车体真值计算。

| 场地 | 单点全程 s | 单点最小净距 m | 三桩 |
| --- | --- | --- | --- |
| 练习 | 4.383 / 5.122 | 0.6267 / 0.6518 | 12.963 s，16 门、6.0017 圈，最小净距 0.1227 m |
| 2024 | 5.325 / 5.296 | 0.1173 / 0.1203 | 第 1、4、5、9、12、13 门禁行 |
| 2025 | 5.188 / 5.235 | 0.1359 / 0.1325 | 第 4、5、12、13 门禁行 |
| 2026 | 两入口启动当拍退出 | 终点禁行，未搜索、未发速 | 第 4、5、12、13 门禁行 |

[MotionChecks.canStart](../../src/main/java/frc/robot/pathplanning/execution/MotionChecks.java) 在首次搜索前检查终点和全程每一道门。禁行时按 `FAULT` 退出并停车。菜单预览只显示任务，启动才记录 `Ready`。

**同一对键分别写入 5.5 和 4.5。** 在本机 NT4 连接仿真，读取初值 5 和 5，再写入并核对日志。单点 Auto 4.884 s，Back 4.478 s。三桩 12.913 s、16 门、6.0026 圈，最小净距 0.1325 m。第 8 门后停用、切到手动开回起点、再选三桩，第二趟仍采用 5.5 和 4.5，完成 16 门、5.9988 圈。这组值只用于验证读写和冻结。

![单点使用共用试值，绕过场中障碍](assets/r23-single.png)

![同进程切换模式再启三桩，首次计算采用相同试值](assets/r23-retained.png)

直接对位从带左面键的驾驶输入启动。2.210 s 到位，保持约 0.310 s，松开时底盘请求为零。图中前两次 `LATERAL` 是原有沿线辅助，`FINAL` 开始才是直接对位。

![直接对位使用同一对增益，到位后按住保持，松开交回驾驶](assets/r23-align.png)

## 首次异常和复跑

- **重启首跑。** 通过首门前，相邻里程计样本间隔 88.880 ms。通过后，估计 x 从 1.0012 m 变到 0.9972 m，y 为 5.1539 m。练习图格距 0.2 m，第 25 行第 4 列占用，第 5 列可通行，行列从零计。触及禁行格当拍仍为精定位，命令记 `FAULT` 并停车。没有等到第 8 门。原日志重算同拍退出。未确定采样间隔拉长的根因。原条件复跑通过，第 8 门中断并从第一门重启，完成 16 门、6.0012 圈。
- **取消首跑。** 松开 Back 后出现相邻日志帧间隔 30.62 ms，物理仿真记录丢时 6 ms，本次判失败。保留原判据，重跑通过。未把仿真丢时归因于寻路。

![首次重启在第 1 门后停止，精定位仍为真](assets/r23-boundary.png)

## r23 验证范围

- macOS、Temurin 25，`./gradlew --offline --max-workers=3 build :simChecks simtestClasses :simulation:buildPhysics --continue`。普通测试 305、驾驶输入 8、独立仿真 54，均通过。构建包含 Spotless。未变的输入和独立仿真任务由 Gradle 复用结果。
- `./gradlew --offline --max-workers=1 :simAcceptance -Pscenario=pathfind-auto -Pworld=practice -Dfrc.sim.vision.streams=false`。同样运行四图组合和练习场 `restart`、`pathfind-cancel`、`pathfind-reject`、`pathfind-blocked-start`、`pathfind-blind`、`teleop`。左面键与等路取消用临时驾驶站输入和判读，已恢复原文件。30 份样本含两份首跑失败，复跑不覆盖首跑。
- 30 份逐一用 `AKIT_LOG_PATH=本次源日志 ./gradlew --offline run -Pworld=对应场地` 重算，`scripts/wpilog_query.py replay-compare` 比较 3,570 对输出。3,516 对原始一致。差异仅 30 对 Console、24 对 Scheduler/Events 字符串。按时间戳、数组原顺序和 JSON 内容核对 776 个调度事件，全部相同。没有历史日志兼容。
- 截图来自本轮 WPILOG 的 AdvantageScope。未连接实车、物理手柄或执行部署，未合入 main。

## r23 逐文件增减

相对 [r22](https://github.com/yuhao1118/frc-2027/commit/6232c6b9e7a23f32ac63b7d7bdf8da83951e4a19)。A 新增截图，M 修改，D 删除。二进制图不计行数。

共 47 个文件，+667/−379 行。生产 Java 共 13 个文件，+250/−257 行，净减 7 行。

```text
  M AGENTS.md  +1/-1  更新寻路装配入口
  M ARCHITECTURE.md  +3/-3  入口、搜索与跟随顺序
  M README.md  +1/-1  共享调参入口
docs/guidance/
  M acceptance.md  +1/-1  验收前核对共用试值
  M calibration.md  +1/-0  切换任务时复查当前值
  M development.md  +1/-1  反馈的验证归属
  M tuning.md  +5/-5  共享键名、采用和回退
docs/reference/
  M logging.md  +2/-2  输入与首次采用的时机
  M verification-scenarios.md  +2/-2  四入口试调和整车预热
specs/20261227-code-readability/assets/
  A r23-align.png  截图  左面键到位与释放
  A r23-boundary.png  截图  重启首跑触及禁行格退出
  A r23-cancelled.png  截图  等待期间禁用
  A r23-onestart.png  截图  单点等路、跟随和停稳
  A r23-retained.png  截图  切换模式后仍使用同一试值
  A r23-single.png  截图  单点绕障
  A r23-six.png  截图  三桩六圈
specs/20261227-code-readability/examples/
  M GateEvents.md  +4/-1  走读 · 多点过门回调接线
  M PathfindToPose.md  +14/-16  走读 · 共用等路和发速
  M PracticeAuto.md  +4/-4  走读 · 任务入口声明许可
  M RoutePlanner.md  +1/-1  走读 · 输入采集与候选处理
  M TunableDouble.md  +3/-3  走读 · 调参随整车生效
specs/20261227-code-readability/
  M plan.md  +24/-17  等路、调参和装配分工
  M report.md  +220/-1  代码对照、时序和验收证据
  M research.md  +16/-1  本队 2025 和现版依赖源码
  M spec.md  +12/-7  r23 范围及用户确认记录
  M tasks.md  +7/-0  任务与复核
  M test-plan.md  +6/-2  实测时序与验收边界
src/main/deploy/
  M README.md  +1/-1  切出三桩后保留试值
src/main/java/frc/robot/
  D PathfindingAssembly.java  +0/-66  删除根包寻路装配对象
  M RobotContainer.java  +27/-9  装配、周期采集与资源清理
src/main/java/frc/robot/commands/drive/
  M DirectDriveToPose.java  +10/-2  读取共享增益、防止非有限速度
  M DriveCommands.java  +39/-4  共用等路与安全检查顺序
  M PathfindThroughPoses.java  +38/-55  直接提交每段、保留全程门号和预算
  M PathfindToPose.java  +36/-47  提交一次、接收可选的接管信号
src/main/java/frc/robot/controls/
  M ControlBindings.java  +20/-27  明示 Back 许可、接管与对位依赖
src/main/java/frc/robot/opmode/auto/
  M PracticeNavigateToGoalOpMode.java  +11/-2  在单点入口声明站点条件
  M PracticeThreePostOpMode.java  +12/-5  只组织门序、许可和调度
src/main/java/frc/robot/pathplanning/
  M AGENTS.md  +4/-4  装配与调参职责
src/main/java/frc/robot/pathplanning/execution/
  M ExecutionLog.java  +1/-3  移除增益日志职责
src/main/java/frc/robot/pathplanning/follower/
  M GatedTrajectoryFollower.java  +8/-0  合成直线预热
  M PoseController.java  +33/-32  管理原生调参、启动快照和采用记录
src/main/java/frc/robot/pathplanning/planner/
  M RoutePlanner.java  +15/-5  原生搜索器生命周期、移除测试专用访问
src/main/java/frc/robot/subsystems/
  M AGENTS.md  +1/-1  容器和底盘装配边界
src/test/java/frc/robot/
  M RobotContainerTest.java  +24/-5  接线、调度和原生调参后端
src/test/java/frc/robot/commands/drive/
  M PathfindToPoseTest.java  +42/-13  注入许可、时钟和受控搜索
src/test/java/frc/robot/pathplanning/follower/
  M GatedTrajectoryFollowerTest.java  +11/-6  验证写入、出发后冻结、无效值拒绝
src/test/java/frc/robot/pathplanning/planner/
  M RoutePlannerTest.java  +6/-23  核查原生线程和地图，移除无关设备
```

## r22 记录

2026-12-28 · r22 · [PR #32](https://github.com/yuhao1118/frc-2027/pull/32) · [本轮需求](spec.md#本轮目标和验收) · [逐文件增减](#本轮逐文件变化) · [r21 原始记录](https://github.com/yuhao1118/frc-2027/blob/6de01e50d538c26c39de0f67856267e50965cc93/specs/20261227-code-readability/report.md)

**四张图用同一个终点。** 练习场、2024、2025 的 Auto 与 Back 都绕障到达 (15.2, 4, 0°)。2026 终点禁行，两个入口都在启动当拍退出。三桩在练习场走完 16 门、6.0012 圈，在年度图遇到禁行门，均在移动前退出。

[MotionChecks.canStart](../../src/main/java/frc/robot/pathplanning/execution/MotionChecks.java) 在第一次搜索前核对目标或完整门序，包含后续停车段。命令记录 `Ready=false`、`FAULT` 后返回，`onExit` 停车、清除搜索。2026 的两次实测都已精确定位，起点可通行。没有候选、轨迹或接触，退出拍为 `Idle`。替身搜索器另核对提交次数为零。

![2026 自动在启动拍直接退出，定位合格，底盘保持 Idle](assets/r22-blocked.png)

2026 单点 Auto，日志 +3.117 s。首次预览的 `Ready` 为空，启动后才有值。回到预览时表格沿用上一条记录，不代表重新判定。

## 九项代码走读

| 项 | 实际变动和保留的原因 |
| --- | --- |
| 1 当季常量和许可 | [FieldConstants.GOAL](../../src/main/java/frc/robot/field/FieldConstants.java) 由[单点 Auto 和 Back](examples/PracticeAuto.md)直接引用。删除目标转发和按图选点。两项 Auto 选择蓝方且无 FMS 的许可，Back 选择蓝方。命令在启动和恢复时检查许可、精定位和急停。响应试验由 Utility 选择练习场走廊。 |
| 2 长实参 | [两条寻路命令](examples/PathfindToPose.md)、直接对位、沿线、遥控和响应试验先取得 `robotVelocity`，再交给 Drive。绑定先建命令与灯效任务，融合先建噪声向量，道具先求场地锚点，仿真先采样再写日志。保留读者一眼可知的取值，如 `drive.stop()` 和 `gate.number()`。 |
| 3 等路 | [单点 run](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) 删除 `awaitRoute`。提交一次后，依次停车、让出、检查、取候选。多点还有停稳续段和剩余时间预算，保留 `awaitSegment`。继续区分等待、失败、已交付，避免把库尚无结果当成失败。 |
| 4 预览 | [ExecutionLog.recordPreview](../../src/main/java/frc/robot/pathplanning/execution/ExecutionLog.java) 只展示任务。两个 `run` 各自算局部 `ready`，只有 `recordStart` 写它。菜单验收独立确认首次预览没有写此键。 |
| 5 原生控制 | [PoseController](../../src/main/java/frc/robot/pathplanning/follower/PoseController.java) 负责原生全向控制、原生 Tunable、每趟冻结与同版回放。标称值归 [TrajectoryConfig](../../src/main/java/frc/robot/pathplanning/input/TrajectoryConfig.java)。沿线和保向只纠正指定轴，保留驾驶员控制的自由度。命令和 OpMode 不读写增益数值。 |
| 6 分支 | [跟随器](../../src/main/java/frc/robot/pathplanning/follower/GatedTrajectoryFollower.java) 从零时差和零速度开始，有上拍才覆盖。机器人配置直接返回，手柄冲突与电源临界状态提前结束，仿真工况改为按场景选择允许值。保留电流缺失、过载和低压的优先级，保留持稳与正常跟随的互斥关系。 |
| 7 对象职责 | [Gate](../../src/main/java/frc/robot/pathplanning/planner/TrajectorySegment.java) 自己判断 `reached`、`canPass`、`readyToSettle`、`crossingForward` 和门前制动。删去 `VisionObservation.hasHeading`、`WorldOptions.world/layoutId` 等转发。保留跟随器的跨拍计时和命令的取消出口。 |
| 8 条件 | [过门](examples/GatedTrajectoryFollower.md) 先判断当前位置，已到就返回。否则必须有上拍且步长 ≤ 50 cm，才计算扫线距离。单标签的歧义、可见面积和距离，Photon 同分排序，Limelight 时延，升梯意图和墙角余量都单独命名。数组下标、空值、时间和传感器有效性仍按顺序短路。 |
| 9 逐门搜索 | [GridSearch → GatePathBuilder](examples/RoutePlanner.md) 每门都取原生候选，删掉先直连再降级。按轮心对角距给切向过渡留空间，再逐边验线。[定时](examples/TrajectoryGenerator.md) 去除原生已做的逐点速度上限复查。保留时间递增、有限速度、编辑器额外限加速度和多圈合成轮速检查。 |

**扫描范围**以起始提交为准。252 份 Java 包括机器人 106、普通测试 57、整车验收 26、独立仿真 57、驾驶站脚本 6。另查 2 份 Python、4 份 Gradle、3 份 C 与 1 份头文件。按多行实参、条件分支、单行转发和混合逻辑查找，再沿调用者复核。两份厂商生成类只读。脚本和原生仿真的数据解析、边界检查、互斥物理分支保持原样。没有新增测试文件或长期验证工具。

## 为什么不能在初始化里等到路径

[本机依赖核对](research.md#当前依赖的控制与搜索接口)和 [LocalADStar 原生接口](https://pathplanner.dev/api/java/com/pathplanner/lib/pathfinding/LocalADStar.html) 都只有提交请求、查询新结果和取最近路径。用项目实际 JAR、练习图和一个原生搜索器，依次提交 3 次单点和 16 道门。每次先立即读，再在独立实验中间隔约 1 ms 查看两端匹配的首个结果。

- 立即可用 **0/19**。三次单点分别为 18.67、12.85、7.44 ms，16 门各需 11.55–17.24 ms。同步等候会超过 10 ms 调度周期。生产代码只在调度前读本拍输入，绝不睡眠或自旋。
- 核对三桩原始采样，8 门末向超过 0.35 rad，3、6、11、15 门的原始折线未通过净空检查。搜索负责绕行，门向接入和连续验线仍有必要。另用多点入口从 x=5、y=4、4.35、3.65 m 分别驶向当季终点做建轨实验，三条直线都被挡住，搜索后 81、77、71 个轨迹节点间逐边可通行。
- 项目锁定的 WPILib 2027.0.0-alpha-8 未提供 `HolonomicDriveController`。采用 PathPlanner 2027.0.0-alpha-4.1 [PPHolonomicDriveController](https://pathplanner.dev/api/java/com/pathplanner/lib/controllers/PPHolonomicDriveController.html)，周期 10 ms，内部使用三个 WPILib PID、连续航向和轨迹前馈。先把原生车体速度换回场地系与上拍一起限加速度，发速时换回车体系。Drive 仍负责唯一一次离散化与最终轮力。

**仍有超周期。** 练习场 Auto 启动拍 25.468 ms，跟随期间另有一拍 16.688 ms，合计 2/476。三桩首次启动拍 32.876 ms，合计 1/1287。2026 自动当拍拒动也用了 26.796 ms。整车周期包含模式切换等工作，不能把整拍耗时归给搜索，更不能据此承诺实车每拍都在 10 ms 内。

## 驾驶站入口实测

| 场地 | Auto / Back 耗时（s） | Auto / Back 最小车体净距（m） | 三桩 |
| --- | --- | --- | --- |
| 练习场 | 4.775 / 4.937 | 0.6366 / 0.6466 | 成功，最小车体净距 0.1328 m |
| 2024 | 5.310 / 5.297 | 0.1203 / 0.1214 | 1、4、5、9、12、13 门禁行 |
| 2025 | 4.976 / 5.130 | 0.1299 / 0.1406 | 4、5、12、13 门禁行 |
| 2026 | 两者均当拍退出 | 未行驶 | 4、5、12、13 门禁行 |

四图均从菜单选择 Auto，手动驾驶用 Back。独立从日志原图换算目标格，三桩从 Choreo 原始编辑点还原门序。[场景](../../src/simtest/java/frc/robot/course/PathfindScenarios.java)负责驾驶站输入，[验收](../../src/simtest/java/frc/robot/course/PathfindChecks.java)核对调度、定位、轨迹、车体真值、接触、方向和停车。16 个地图与入口组合全部通过，包含各图禁用切换、故意给无效选项和重连。

![单点 Auto 按本次搜索结果绕过中央障碍和立柱](assets/r22-goal.png)

练习场 Auto，日志 +5.532 s。青线为生成的参考，车模显示物理真值。交付和首次发速同拍，距启动 35.662 ms。

![三桩参考曲线与实际车位](assets/r22-gates.png)

练习场三桩，日志 +9.769 s。轨迹交付 283.880 ms，首次发速 294.106 ms。按放线位置逐门查真值速度方向，15 门顺向通过，第 16 门低速持稳。整趟 12.884 s，建轨最小净距 0.1602 m，真值累计转动 6.0012 圈。

- **直接对位**用临时驾驶站输入在原 `teleop` 场景末尾按住左面键。2.221 s 达标，保持 0.310 s 后松开，真值 (3.0003, 3.0006) m。撤下临时输入后重跑标准 `teleop`，通过侧向接管、松开重按和断连停车。
- **中断与重启**在第 8 门取消，取消当拍 Idle。禁用后物理车仍滑行 0.5171 m。手动开回后从首门重新走完，5.9999 圈，净距 0.1177 m。另测松键、推杆、锁轮、断连、禁用、切模式、无定位、禁行起点、红方和未知联盟。急停由普通测试设置驾驶站状态验证。
- **在线反馈**在本机仿真选中三桩后写入 5.5 / 4.5。日志确认两个输入和实际采用值，完成 16 门、6.0028 圈，真值净距 0.1311 m。单趟用于确认生效，不能说明哪一组更优。

![同版重放三桩，原始与重算门号同步，增益 5.5 和 4.5，终态成功](assets/r22-replay.png)

同一趟非默认增益回放，日志 +16.489 s。前两列为原始与重算的 `Passed`，右侧为重算的两项增益与结果。

## 怎样复核

- **普通测试**在 macOS、JDK 25 上执行 `./gradlew --offline build :simChecks simtestClasses :simulation:buildPhysics`，Spotless 通过。机器人 305、物理仿真库 54、驾驶站 8，共 367 项，无失败或跳过。包含 Gradle 判定已是最新的任务。没有改依赖、生成类、实车标定或物理模型。
- **SIM**用 `./gradlew --offline --max-workers=1 :simAcceptance -Pscenario=pathfind-auto -Pworld=practice -Dfrc.sim.vision.streams=false`。四张图各跑 `pathfind-auto`、`pathfind-teleop`、`pathfind-three-post`、`pathfind-menu`。加上调参、左面键、标准遥控、重启、取消、拒动、禁行起点和失视恢复，共 24 份核心样本。另跑两次偏移起点及 `arena-vision`、`arena-power`、`elevator`、`drive-response-forward`。后者行程 1.9943 m，最旧信号 9.0 ms。[标准命令和摆位](../../docs/reference/verification-scenarios.md#动态寻路)。
- **REPLAY**用 `AKIT_LOG_PATH=本次源日志 ./gradlew --offline run`，再用 `scripts/wpilog_query.py replay-compare` 对照原生重算日志。核心 24 份共 2,857 对输出，2,813 对原始相同。24 对 Console 和 20 对 Scheduler/Events 文本不同。对原始和重算事件按时间戳、数组顺序和解析后的 JSON 内容核对，576 个事件全部相同。没有忽略时序或重新排序。另四项相关场景和两次跨图启动配置回放的 108 个事件也一致，其他控制输出无差异。跨图用练习场配置回放 2024 单点、2025 配置回放练习场三桩。仅验同版输入。
- **失败和复跑**首轮容器测试多读一拍候选，改为只在调度前采集。2026 自动拒动时没有创建速度字段，改查 Idle、候选、车体和接触，手动恢复默认驾驶时另查零速。删除转发后补齐仿真和测试调用者。首次 2024 Back 实测丢时 2 ms，该次仍判失败，未确定原因。相同条件单独复跑及最终整套复跑均通过，未放宽判据。
- **边界**没有实车、实体手柄或地毯标定结果。未部署，未合入 main。图中都是本次 WPILOG 的 AdvantageScope 原始截图。

## 本轮逐文件变化

本表只对照 PR 上一轮 r21。`A` 新增，`M` 修改，数字是 Git 增删行数。二进制截图单列。更早的记录按当时的代码和入口阅读，验收结论以本轮为准。

共 88 个文件，+1327/−1832 行。机器人与独立仿真生产 Java 共 44 个文件，+755/−770 行。

```text
  M ARCHITECTURE.md  +4/-4  当前装配与单拍调用
  M README.md  +1/-1  驾驶入口和禁行行为
docs/guidance/
  M acceptance.md  +4/-4  先看定位和目标再启动
  M code-style.md  +5/-5  等待示例与真实代码同步
  M tuning.md  +2/-2  标称值归属与调参时机
docs/reference/
  M logging.md  +3/-3  区分预览和启动许可
  M verification-scenarios.md  +1/-1  四图固定终点与判据
simulation/robots/combat-a/java/combata/logging/
  M ChassisLog.java  +10/-12  分开力矩、车体轮廓和记录
  M PowerLog.java  +8/-9  分开电池采样和记录
  M WorldLog.java  +5/-7  先取求解时长再记录
simulation/robots/combat-a/java/combata/world/
  M WorldAssembly.java  +2/-1  从场地定义取得世界
  M WorldOptions.java  +27/-45  删除场地转发，按场景选允许值
specs/20261227-code-readability/assets/
  A r22-blocked.png  截图  禁行退出截图
  A r22-gates.png  截图  三桩过门截图
  A r22-goal.png  截图  单点绕障截图
  A r22-replay.png  截图  非默认增益回放截图
specs/20261227-code-readability/examples/
  M DriveResponse.md  +1/-68  走读 · 走廊由装配提供，单独计算车速
  M GateEvents.md  +2/-2  走读 · 门事件调用者提供许可
  M GatedTrajectoryFollower.md  +6/-59  走读 · 默认首拍，保留推进和计时
  M MotionChecks.md  +7/-56  走读 · 起步前核完整目标，跟随查扫线
  M PathfindToPose.md  +19/-200  走读 · 显式等候、接管和发速
  M PowerManager.md  +5/-90  走读 · 区分保护与恢复出口
  M PracticeAuto.md  +9/-86  走读 · Auto 和 Back 装配
  M RoutePlanner.md  +5/-107  走读 · 开始即提交，按拍接门
  M TrajectoryGenerator.md  +4/-63  走读 · 删除重复限速检查
  M TunableDouble.md  +6/-39  走读 · 调参到回放的实际顺序
specs/20261227-code-readability/
  M plan.md  +28/-95  责任、目录与调用顺序
  M report.md  +206/-1  本轮证据、限制与逐文件增减
  M research.md  +6/-0  锁定依赖与取舍
  M spec.md  +17/-8  r22 需求和批准历史
  M tasks.md  +6/-0  进度和复查记录
  M test-plan.md  +5/-1  禁行、原生接口和验收范围
src/main/deploy/
  M README.md  +4/-4  各图启动与部署资源
src/main/java/frc/robot/
  M PathfindingAssembly.java  +13/-8  站点许可和原生预热
  M Robot.java  +10/-15  直接返回对应车型配置
src/main/java/frc/robot/commands/drive/
  M AssistDriveAlongLine.java  +15/-21  读手柄，按轴请求速度
  M DirectDriveToPose.java  +10/-13  使用静止参考和统一限幅
  M DriveCommands.java  +3/-35  只留输入、许可和稳定判断
  M DriveResponse.java  +16/-15  走廊由装配提供，单独计算车速
  M DriveWithHeading.java  +5/-1  按驾驶员意图只修正航向
  M PathfindThroughPoses.java  +24/-54  启动整序列预检和分段跟随
  M PathfindToPose.java  +49/-74  显式等候、接管和发速
  M TeleopDrive.java  +3/-2  先取车体速度再提交
  M WheelRadiusCalibration.java  +2/-1  单独计算角速度
src/main/java/frc/robot/controls/
  M ControlBindings.java  +33/-47  明确命令、许可和灯效任务
  M DriverControls.java  +22/-12  手柄冲突、重按和优先级
src/main/java/frc/robot/field/
  A FieldConstants.java  +12/-0  当季目标坐标
  M FieldGrid.java  +5/-0  练习场走廊通行
src/main/java/frc/robot/opmode/auto/
  M PracticeNavigateToGoalOpMode.java  +8/-18  直接使用场地常量
  M PracticeThreePostOpMode.java  +8/-42  给出切向和通道生命周期
src/main/java/frc/robot/opmode/utility/
  M ResponseOpModes.java  +8/-8  选择响应试验通行条件
src/main/java/frc/robot/pathplanning/
  M AGENTS.md  +7/-7  四阶段分工和命令选择
src/main/java/frc/robot/pathplanning/execution/
  M ExecutionLog.java  +12/-17  只在启动时写许可
  M MotionChecks.java  +31/-21  起步前核完整目标，跟随查扫线
src/main/java/frc/robot/pathplanning/follower/
  M GatedTrajectoryFollower.java  +10/-82  默认首拍，保留推进和计时
  M PoseController.java  +116/-7  原生反馈、标量辅助和调参
src/main/java/frc/robot/pathplanning/input/
  M ChoreoWaypoints.java  +2/-3  读点时明确相邻距离
  M NavigationGrid.java  +0/-2  去掉地图身份要求
  M TrajectoryConfig.java  +20/-20  标称值、驾驶限幅和过渡尺度
src/main/java/frc/robot/pathplanning/planner/
  M GatePathBuilder.java  +39/-49  沿搜索结果按门向接入
  M GridSearch.java  +48/-26  按段准备障碍，接收原生候选
  M RoutePlanner.java  +15/-15  开始即提交，按拍接门
  M TrajectoryGenerator.java  +31/-39  删除重复限速检查
  M TrajectorySegment.java  +81/-1  门负责位置、速度和制动判定
src/main/java/frc/robot/robotstate/
  M GamePieceState.java  +4/-2  复用分组及场地锚点
src/main/java/frc/robot/subsystems/drive/
  M Drive.java  +0/-5  去掉寻路反馈参数
  M DrivePoseEstimator.java  +6/-7  命名短缺口和测量噪声
src/main/java/frc/robot/subsystems/power/
  M PowerManager.java  +13/-7  区分保护与恢复出口
src/main/java/frc/robot/subsystems/vision/
  M SingleTagQuality.java  +6/-6  分开歧义、面积和距离
  M VisionObservation.java  +0/-4  删除航向转发
src/main/java/frc/robot/subsystems/vision/limelight/
  M LimelightFrameAdapter.java  +7/-7  区分采集时间和两类时延
src/main/java/frc/robot/subsystems/vision/photon/
  M PhotonFrameAdapter.java  +12/-5  明确歧义同分的取舍
src/main/java/frc/robot/superstructure/
  M Superstructure.java  +4/-5  上升意图与设备状态分开
src/simtest/java/frc/robot/course/
  M PathfindChecks.java  +78/-31  独立查禁行、搜索、方向和停车
  M PathfindScenarios.java  +3/-10  来自真实菜单和定位的启动条件
src/simtest/java/frc/robot/drive/
  M ArenaChecks.java  +13/-10  从场地定义核世界
  M ArenaScenario.java  +1/-1  按场地定义选择驾驶
src/test/java/combata/world/
  M SeasonGeometryTest.java  +1/-1  核对实际布局
  M WorldOptionsTest.java  +1/-1  核对场地定义
src/test/java/frc/robot/
  M RobotContainerTest.java  +12/-8  调度前只取一次原始候选
src/test/java/frc/robot/commands/drive/
  M DriveAssistTest.java  +14/-14  保向与接管行为
  M DriveResponseTest.java  +2/-1  使用真实走廊许可
  M PathfindToPoseTest.java  +22/-18  站点、禁行、取消和提交次数
src/test/java/frc/robot/field/
  M FieldGridTest.java  +5/-27  固定目标与各图通行性
src/test/java/frc/robot/opmode/auto/
  M PracticeThreePostOpModeTest.java  +11/-6  门序前检和逐门搜索
src/test/java/frc/robot/pathplanning/follower/
  M GatedTrajectoryFollowerTest.java  +30/-14  原生反馈、无效值和相位
src/test/java/frc/robot/pathplanning/planner/
  M PathfindingRig.java  +7/-5  逐门提供搜索候选
  M RoutePlannerTest.java  +9/-9  后段禁行、交付和地图接口
```

## r21 记录

2026-12-28 · r21 · [草稿 PR #32](https://github.com/yuhao1118/frc-2027/pull/32) · [命令源码走读](examples/PathfindToPose.md) · [逐文件增减](plan.md#文件预算和命名) · [上一版](#r19-和-r20-记录)

**删除 `PathfindCommand`，两个命令各自实现 WPILib `Command`。** 单点顺着 [run → awaitRoute → 发速 → onExit](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) 读到底，多点在 [run → awaitSegment → follow](../../src/main/java/frc/robot/commands/drive/PathfindThroughPoses.java) 里能看到实际过门和停车续段。两者共用规划、跟随、运动检查和记录。近点仍由 `DirectDriveToPose` 直接对位。

只看生命周期时，单点从两个文件合计 271 行变为一个 184 行文件，多点从两个文件合计 314 行变为一个 233 行文件。原来的 225 行父类在仓库中只算一次。保留两处独立的调度代码后，本轮生产 Java **净增 99 行**，计入普通测试后净增 96 行。没有新增 Java 文件。

## 发车和停车实测

macOS 桌面首轮 **22/22** 符合预期，全部零接触。下表以命令调度为零点，列出练习场的轨迹交付、首次速度请求、结束时刻和车体真值。停车误差取停车观察期的最大值。

| 试次 | 交付 / 发速 ms | 耗时 s | 通过门数 / 自转圈数 | 最小净距 m | 停车误差 m |
| --- | ---: | ---: | ---: | ---: | ---: |
| 单点 Auto `1a2a3928` | 32.98 / 32.98 | 4.840 | — | 0.6445 | 0.0106 |
| Back `d64252fd` | 20.09 / 20.09 | 4.846 | — | 0.6419 | 0.0102 |
| 三桩 5 / 5 `18240a27` | 183.08 / 191.26 | 13.002 | 16 / 6.0017 | 0.1060 | 0.0083 |
| 三桩 5.5 / 4.5 `a0118920` | 189.82 / 198.88 | 12.160 | 16 / 6.0036 | 0.1522 | 0.0145 |
| 同进程第二趟 `aa4b931c` | 169.99 / 179.90 | 12.550 | 16 / 6.0010 | 0.1380 | 0.0109 |

- 练习场与 2024、2025、2026 的 Auto 和 Back 共八次单点均在交付当拍发速。四场菜单都能选择两个 Auto。三份年度地图的三桩门位受阻，均为 `FAULT`，无轨迹、无速度请求。
- 三桩在组合轮速预检后的下一拍发速。同进程重启首趟第 8 门取消，下一趟从零计数，再次通过 16 门。取消和接管 `2da37076`、联盟拒动 `932a850d`、定位恢复 `b4b7f2a5`、起点受阻 `a7a60acb` 均符合原判据。
- [原生调度器测试](../../src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java)覆盖停车续段、一次交付门号 1、2、3 和取消与候选同拍到达。另做一次临时边界验证，在第二段已经发速的 2.04 s 将测试时钟推进到整趟的 14.00 s。当拍停车，无额外速度写入，门号停在 1。已恢复原三门成功测试，没有增加常驻用例。

## 同一输入的对照

| 输入 | 日志数 | 配对记录 | 速度请求 | 调度事件 | 有浮点尾差的记录 / 最大差值（约） |
| --- | ---: | ---: | ---: | ---: | ---: |
| r21 实跑，r21 回放 | 22 | 92,752 | 8,626 | 502 | 20 / 1.03×10⁻¹³ |
| r20 原始输入，r21 重算 | 25 | 116,637 | 10,967 | 584 | 7 / 8.88×10⁻¹⁶ |

每组覆盖 30 个关注键，逐时间戳核对实际出现的记录。速度请求、调度事件次序、交付时序、过门和停车结果一致。尾差仅涉及可执行速度、轮目标或轮力，均低于 10⁻⁹。原始 CSV 还列出控制台差异和事件 JSON 键序，事件按对象比较，未把缺字段算成零。

**保留原失败样本。** r20 [第 15 门后的采样中断](#同进程重启为什么停车)在新代码上仍于采样年龄 104.960 ms 的同一拍记录 `FAULT` 和 `Idle`。本轮重启通过仅说明新试次完成，没有证据表明采样中断已消失。未调整 100 ms 保护。

本地构建和 Spotless 通过。366 项测试无失败、无跳过，含本次执行的机器人 306 项及 Gradle 复用的仿真库 52 项、驾驶站 8 项。先行的 71 项相关测试包含在内。22 个场景在驾驶站启动期间共 11,102 个整车周期，36 个超过 10 ms，最长 33.611 ms，出现在菜单场景。未单计寻路耗时。未部署、未操作实车。

## 本次 AdvantageScope 画面

![单点 Auto 启动后 2.10 秒，青色轨迹绕开中间障碍，朝绿色停车框行驶](assets/r21-single.png)

练习场 `1a2a3928`。黄十字为起点，蓝车为仿真真值。

![三桩启动后 5.49 秒，蓝车绕桩，黄色外框为参考](assets/r21-field.png)

`a0118920` 通过 NT 写入平移 5.5、航向 4.5，启动原三桩 Auto。

![同一试次回放，输入、实跑及重算增益一致，依次通过 16 门，结果 SUCCESS](assets/r21-replay.png)

回放表从左到右显示启动时记录的两个值、原跟随器使用值、回放重算值、已通过的门数和结果。

## 复验本轮命令

原始日志留在本地。截图随报告入库，本次启动的模拟器、NT 客户端与取图会话均已退出。以下命令在工程根目录依次执行。

```sh
./gradlew build spotlessCheck :simChecks -PtestTier=withSpecial :simtestClasses :stageDeploy
./gradlew :simAcceptance -Pscenario=pathfind-auto
./gradlew :simAcceptance -Pscenario=pathfind-teleop
./gradlew :simAcceptance -Pscenario=pathfind-three-post
./gradlew :simAcceptance -Pscenario=restart
```

前面三个寻路场景和 `pathfind-menu` 在默认练习场、`-Pworld=2024`、`-Pworld=2025`、`-Pworld=2026` 各跑一次。练习场另跑 `pathfind-cancel` 和 `pathfind-reject`（`-Dfrc.sim.pose=5,4,0`）、`pathfind-blind`（`9.8,4,0`）及 `pathfind-blocked-start`（`7.2,4,0`）。额外的三桩试次在启动前通过[两个原生键](examples/TunableDouble.md)写入 5.5 和 4.5。

将 `SOURCE` 设为一次试跑输出的源日志绝对路径。练习场输入用 `AKIT_LOG_PATH="$SOURCE" ./gradlew :run -Pworld=2025` 重算，年度场地输入省略 `-Pworld`，核对回放按记录恢复地图。将 `REPLAY` 设为重算文件路径，执行 `python3 scripts/wpilog_query.py replay-compare "$REPLAY" --out /tmp/pathfinding-replay.csv` 查看差异。

---

## r19 和 r20 记录

以下记录保留当时的代码结构和试次。

2026-12-28 · r19 和 r20 · [草稿 PR #32](https://github.com/yuhao1118/frc-2027/pull/32) · [逐文件行数和理由](https://github.com/yuhao1118/frc-2027/blob/9267f1d391348c922535d3bf0f1276f7ea043732/specs/20261227-code-readability/plan.md#文件预算和命名) · [三个命令怎样发车](https://github.com/yuhao1118/frc-2027/blob/9267f1d391348c922535d3bf0f1276f7ea043732/specs/20261227-code-readability/examples/PathfindToPose.md) · [共用的速度公式](https://github.com/yuhao1118/frc-2027/blob/9267f1d391348c922535d3bf0f1276f7ea043732/specs/20261227-code-readability/examples/GatedTrajectoryFollower.md)

**生产 Java 净减 52 行，含测试净减 143 行。** 对比[上次文件复审](https://github.com/yuhao1118/frc-2027/blob/bab442be3bbc5dec17ef3308b46d762421c5bd39/specs/20261227-code-readability/report.md)，四层寻路库从 1,911 行降至 1,820 行。单点命令从 280 行变为 46 行。新多点命令 89 行，共用的寻路执行代码 225 行。三个寻路相关文件合计增 80 行，计入上述总数。删掉容器里的目标、`RouteGoal`、40 cm 自动切换和短线跟随特例。四场的单点坐标只在 OpMode 维护，多点门序只在 `.traj` 维护。

**整车首轮 23/24 通过。** [一次重启在第 15 门后因定位失效停车](#同进程重启为什么停车)。同条件只复核一次，完成 16 门和六圈。首轮与复核全部 25 份日志回放一致，含原失败。另用现有模拟驾驶站核对近点对位及回放。全程在 macOS 桌面执行，未部署、未操作实车。

## 从手柄到静止目标

[直接对位](../../src/main/java/frc/robot/commands/drive/DirectDriveToPose.java) 仅用于已知净空区域。默认 `teleop` 场景覆盖侧向对齐。为单独核对近点，在同一场景前临时按住 Xbox X 键 3.25 s，转向接管 0.14 s，继续按住 0.28 s，释放 0.32 s，再按 0.18 s 后松开。沿用原机器人、场地和判据，取证后撤去临时按键并重新编译。未把这次补测算进首轮。

- `9b10f373` 从练习场 (2, 2) 朝 (3, 3) 对位。以驾驶站启动为零点，0.060 s 进入接近阶段，0.940 s 切最终点，2.951 s 首次稳定，位置误差 7.9 mm。按住期间继续保持，全程没有提交搜索或生成轨迹。
- 3.311 s 接管当拍 `MANUAL_OVERRIDE` 和 `Idle`，下一拍交给手动转向，按住未重启。重新按键后在 4.250 s 释放，`CANCELLED`，默认驾驶同拍发出 (0, 0, 0)。零接触。
- 同版回放核对 22 个实际出现的键，含 7 个 `Assist` 字段。5,572 条配对记录中 527 条速度请求与 52 个调度事件一致，10 条执行速度、轮力或轮目标尾差最大 1.78×10⁻¹⁵。

## 单点自动和 Back

同一行先列 Auto，再列 Back。两者复用 [target(map)](../../src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java)，练习场为 (15.2, 4.0, 0°)，三个年度场地为 (7.25, 4.05, 0°)。8 次均交付当拍发速。耗时从调度到完成，停车误差取停车观察期的最大真值，净距由物理真值计算。

| 场地 | 试次 | 耗时 s | 最小净距 m | 停车误差 m | 首次发速 ms |
| --- | --- | --- | --- | --- | --- |
| 练习场 | 2f49bcb0 / 4972bc80 | 4.368 / 4.677 | 0.6414 / 0.6386 | 0.0134 / 0.0106 | 31.55 / 19.70 |
| 2024 | 62f0322a / f35525d6 | 2.965 / 2.977 | 0.1400 / 0.1359 | 0.0170 / 0.0121 | 34.93 / 20.69 |
| 2025 | b94da2b9 / 6c993ac9 | 3.125 / 3.115 | 0.1174 / 0.1159 | 0.0109 / 0.0122 | 23.93 / 19.18 |
| 2026 | 20f194b1 / 77ad104f | 3.427 / 3.438 | 0.2555 / 0.2613 | 0.0098 / 0.0117 | 34.16 / 10.02 |

![练习场单点从黄十字绕过障碍前往绿色停车框](assets/r20-single.png)

`2f49bcb0` 的 AdvantageScope 画面，调度后 2.10 s。青线是交付的轨迹，黄色外框是当拍参考，蓝车是仿真真值。即使距离只有 39 cm，只要调用方选 `PathfindToPose` 就会提交搜索。无候选时停车等至超时的边界由[现有命令测试](../../src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java)覆盖。

## 多点过门和六圈

[多点命令](../../src/main/java/frc/robot/commands/drive/PathfindThroughPoses.java)单独负责停车后续段和[实测过门通知](examples/GateEvents.md)。三桩只有末门停车。下表各趟均通过 16 门，组合轮速预检后隔一拍发速。时间从命令启动算起，跟随误差为沿途最大值。只列成功交付的完整趟次，首次重启失败详见下节。

| 试次 | 平移 / 航向 P | 交付 / 发速 ms | 耗时 s | 真值自转圈数 | 最小净距 m | 跟随误差 m | 停车误差 m |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: |
| 默认增益 5ee44bdb | 5 / 5 | 188.50 / 198.33 | 12.759 | 6.0025 | 0.1214 | 0.1215 | 0.0083 |
| 经 NT 调参 6e8051f1 | 5.5 / 4.5 | 187.84 / 197.65 | 12.678 | 6.0033 | 0.1337 | 0.0933 | 0.0101 |
| 重启复核的第二趟 ea86e28b | 5 / 5 | 170.01 / 178.98 | 12.529 | 6.0015 | 0.1354 | 0.1060 | 0.0119 |

![三桩在两个桩间换向，青线是整段轨迹](assets/r20-field.png)

`6e8051f1` 调度后 5.49 s。三桩继续使用原生 Tunable，两轴同时改到 5.5 和 4.5，各自在启动时记一次。单次样本不用于判断哪组增益更优。

![输入、原车输出、同版回放两项增益一致，实际通过 16 门并成功](assets/r20-replay.png)

同一趟的 AdvantageScope 回放。从左到右依次为输入、实际生效值、回放生效值、过门数和结果。末门稳定后才出现 `16` 与 `SUCCESS`。

## 同进程重启为什么停车

- 首次 `d4e405e1` 与复核 `ea86e28b` 都用 `restart`、练习场默认起点、蓝方、种子 6766 和增益 5 / 5。首次在第 8 门取消，驾驶归位后第二趟从 0 起算。第 15 门后，启动约 12.601 s 时定位失效，跟随误差仅 0.0243 m。`FAULT` 与 `Idle` 同拍，未自行重启。
- 失效前后的有效里程计采样为 1118918.041628 s、1118918.292073 s，间隔 **250.445 ms**。触发拍距上一采样的时间由 95.002 ms 到 104.960 ms，超过[现有 100 ms 限值](../../src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java)。该拍全车周期 2.957 ms，设备仍连接，无复位、丢样计数和物理接触。约 150 ms 后恢复健康。记录能确认保护为何触发，不能确定上游为何停采。
- 保留第一次失败，同条件只加一次。复核仍在第 8 门取消，次趟从 0 走完 16 门。未改定位、超时或停车门限。这个样本量无法估计重启成功率。[更早的主分支重启对照](#同进程三桩重启对照)只作历史背景。
- r19 分开命令前也保留了首轮 23/24 的一次失败。2024 单点 `3027fc6f` 采样年龄从 93.011 到 102.964 ms 后停车，同条件复核 `0de2e71a` 通过。把该失败输入及拆分前成功重启 `d92c6353` 交给 r20 重算，仅在比较调度事件时对齐多点命令名。30 个键共 22,885 条配对记录，2,218 条速度请求和 52 个调度事件一致。两种结果均复现。没有在机器人代码里保留旧名或旧输入协议。

## 其余场景和回放范围

- 本地 `./gradlew build spotlessCheck :simChecks -PtestTier=withSpecial :simtestClasses :stageDeploy` 通过。JUnit **366 项**，执行机器人 306 项，复用 Gradle 判定未变的仿真库 52 项和模拟驾驶站 8 项。零失败、零跳过。普通测试另核对过门动作只交付一次、中途停车续段、持稳超时和定位失效。
- 四场菜单均保留两个 Auto。未选三桩不读 `Editor`。四次选项切换和七次三桩场景中，首次记录的内容与原文件逐字一致，该拍整车周期为 6.521–15.653 ms，均在启动前。相同的值可能被日志去重，不能据此统计重新选择时的读盘次数。
- 年度地图的三桩由几何判定停车。2024 禁行门为 1、4、5、9、12、13，2025 和 2026 均为 4、5、12、13。三次均无轨迹、无速度。组合取消与接管、错误联盟、定位未就绪再恢复、受阻起点、2026 通道和手动驾驶均通过各自场景断言。
- 首轮与重启复核 25 次均无物理接触。驾驶站启动期间 14,022 个全车周期中 42 个超过 10 ms，最长 34.832 ms，发生在 2024 菜单场景。此数字包含整车开销，未单独计量寻路。
- 25 份同版 REPLAY 共覆盖 30 个关注键，逐时间戳核对 116,637 条配对记录。其中 10,967 条速度请求、584 个调度事件一致。7 条轮目标尾差最大 8.89×10⁻¹⁶，低于 10⁻⁹。原始 CSV 另有控制台输出和事件 JSON 键序差异。事件按对象比较并保留次序。缺失的键未作零值处理。

---

## r18 文件复审记录

下文记录各版当时的实现和试次，当前版以上述结果为准。

2026-12-28 · Full r18 文件复审 · [草稿 PR #32](https://github.com/yuhao1118/frc-2027/pull/32) · [14 个文件逐一对照](https://github.com/yuhao1118/frc-2027/blob/bab442be3bbc5dec17ef3308b46d762421c5bd39/specs/20261227-code-readability/plan.md#文件预算和命名) · [三种目标的入口](examples/RoutePlanner.md) · [改前版本](https://github.com/yuhao1118/frc-2027/blob/63f9f20802c29b890bea43196da8ff1a4fa2b698/specs/20261227-code-readability/report.md)

**寻路从 14 个 Java 文件、2,004 行减到 12 个文件、1,911 行。** 改纠偏只读[跟随器](examples/GatedTrajectoryFollower.md)，改制动和双弯速度只读[建轨](examples/TrajectoryGenerator.md)。两处都不必追到第二个速度类。`ExecutionLog` 保留预览、清理和阶段记录，命令决定何时发速。这一轮没有改容器里的目标归属。

- **普通测试。** 本地构建与 Spotless 通过。369 项无失败或跳过，机器人 309 项本次运行，仿真库 52 项和驾驶站 8 项由 Gradle 复用未变结果。临时撤掉削峰时，双弯中点车速由 2.156 升至 2.531 m/s。按真实位置采样的[双弯测试](research.md#双弯速度对照)能检出这个变化，已恢复正常代码。
- **同一输入对照。** 将[改前的 26 份日志](https://github.com/yuhao1118/frc-2027/blob/63f9f20802c29b890bea43196da8ff1a4fa2b698/specs/20261227-code-readability/report.md#逐拍回放和周期)放到本次代码上重算，包含原来失败的试次。30 个关注键共 121,644 条配对记录，11,253 条速度请求与 626 个调度事件一致。仅 16 条轮组目标有浮点尾差，最大 4.44×10⁻¹⁶。保留旧日志作对照，未加入兼容逻辑。
- **本版整车。** 24 个独立 SIM 进程均通过各自判据，均无物理接触。含应当拒动的情况。24 份新日志同版回放，30 个关注键共 96,570 条记录，其中 8,934 条速度请求、546 个调度事件。请求、过门、增益和退出一致。55 条执行速度、轮组目标或轮力记录有浮点尾差，最大 1.85×10⁻¹³，低于 10⁻⁹。
- **边界。** 驾驶站启动期间 11,955 个全车周期有 38 个超过 10 ms，最长 33.190 ms 出现在练习场菜单场景。没有单独计量寻路耗时。仅桌面 SIM 和 REPLAY，未测实车或部署。

## 改路线速度与跟随反馈

![练习场三桩，实际车体穿过左桩与中桩之间，青色为该趟实时参考](assets/r18-follow-field.png)

图 1　`949d2285`，+9.202 s。期望沿实时参考通过两桩之间。此时通过第 7 门，车体在左桩和中桩之间，正在接近第 8 门。完整日志中真值最小净距 0.1220 m，最大跟偏 0.1048 m。要改变某个弯的目标车速，先看[编辑点和区间限速](examples/TrajectoryGenerator.md#场边想让第-7-门慢一点)。

![同一趟的启动输入、实际采用增益与回放增益，门号从零到十六](assets/r18-follow-replay.png)

图 2　同一趟重算。要调跟随纠偏，选三桩后在本机 NT 写 `/Tunables/ThreePost/KpXy` 为 5.5、`KpHeading` 为 4.5。+3.715 s 启动读取，+3.913 s 跟随采用。表中三对数依次为输入、原运行、同版回放。+16.565 s 可见第 16 门和 `SUCCESS`。六圈看下表的连续真值转角。

## 本次试跑记录

计时从 `PathfindToPose` 的调度开始，交付看轨迹第一次出现，发速看底盘第一次收到 `Velocity` 请求。完成按命令结束计时。单点交付同拍发速，多圈交付下一拍发速。净距取最小值，跟偏和停后真值偏差取最大值，最后一列为该趟命令活动期全车超 10 ms 帧数 / 总帧数及最长周期。

| 场景与试次 | 交付 / 发速 ms | 完成 s | 跟偏 m | 真值净距 m | 停后 m | 自转圈数 | 超周期 · 最长 ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 练习场 Auto `1fc015db` | 43.973 / 43.973 | 4.730 | 0.1547 | 0.6518 | 0.0091 | — | 2/472 · 23.296 |
| 练习场 Back `3073937f` | 19.700 / 19.700 | 4.477 | 0.0593 | 0.6424 | 0.0134 | — | 1/448 · 15.727 |
| 2024 Auto `c892272c` | 37.176 / 37.176 | 2.964 | 0.0575 | 0.1383 | 0.0133 | — | 2/295 · 25.265 |
| 2024 Back `561dd875` | 10.118 / 10.118 | 3.605 | 0.0415 | 0.0953 | 0.0117 | — | 1/361 · 14.357 |
| 2025 Auto `05aa7224` | 33.031 / 33.031 | 3.136 | 0.0365 | 0.1190 | 0.0080 | — | 2/313 · 22.594 |
| 2025 Back `d289b473` | 9.973 / 9.973 | 3.105 | 0.0438 | 0.1171 | 0.0104 | — | 1/311 · 14.283 |
| 2026 Auto `d23cbc9e` | 33.898 / 33.898 | 3.570 | 0.0370 | 0.2602 | 0.0084 | — | 2/356 · 22.777 |
| 2026 Back `32e5e75a` | 20.251 / 20.251 | 3.568 | 0.0596 | 0.2572 | 0.0110 | — | 1/357 · 16.924 |
| 默认三桩 `4519c08d` | 188.217 / 198.304 | 12.700 | 0.0988 | 0.1309 | 0.0107 | 6.0024 | 2/1269 · 28.089 |
| 5.5 / 4.5 三桩 `949d2285` | 188.951 / 197.798 | 12.849 | 0.1048 | 0.1220 | 0.0086 | 6.0014 | 1/1284 · 27.588 |
| 同进程第 2 趟 `0b0f340e` | 170.994 / 179.882 | 12.611 | 0.1153 | 0.1256 | 0.0100 | 6.0009 | 0/1262 · 9.201 |

- `0b0f340e` 第一趟在第 8 门取消，未交付第 9 门。手动归位后第二趟从头走完 16 门。只有这一组同进程复查，不能据此推定长期重启成功率。
- 四场菜单切换与重连依次为练习场 `be2e5056`、2024 `baabeeb5`、2025 `e9f4189d`、2026 `45df0256`。均可选两项 Auto。年度三桩依次为 `2847de14`、`b42dd8d1`、`c425ae3c`。2024 禁行门为 1、4、5、9、12、13，另两场为 4、5、12、13。三次均由实际地图拒动，无发速。
- 取消与接管 `5633cbb0` 七段通过。错误或未知联盟 `effbbd3f` 和禁行起点 `73e3776a` 各在请求时拒动。精度不足 `94b5452c` 先拒动，重新取景确认定位后再按 Back 成功。另有 2026 开口穿越 `f9222e1d` 和常规驾驶 `3032149c` 通过。

**复查。** macOS 27.3 arm64、JDK 25.0.4.1、Gradle 9.4.1、MuJoCo 3.11.0、Combat A。用[已有场景与参数](test-plan.md#运行顺序)串行运行。练习场日志以本地 2025 资源重算，年度场地反用练习场。`scripts/wpilog_query.py replay-compare` 报出 24 份控制台和 20 份调度 JSON 文本差异。按原序逐事件解码后只有对象键序不同。另核对[关注字段](#逐拍回放和周期)的类型、更新时刻和数值。仿真真值、控制台与耗时不用于控制一致性判断。原始 WPILOG 未入库。

---

## 上次复审的单点绕障、三桩六圈和调参回放

以下保留上次复审及更早的实测。对应版本的文件、行数和失败样本单列。

2026-12-28 · Full r18 · [草稿 PR #32](https://github.com/yuhao1118/frc-2027/pull/32) · [当时的逐文件对照](https://github.com/yuhao1118/frc-2027/blob/63f9f20802c29b890bea43196da8ff1a4fa2b698/specs/20261227-code-readability/plan.md#文件预算和命名) · [命令源码](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) · [设计与外队源码](research.md#哪些值真的有消费者) · [历次批准](spec.md#版本与状态)

**两个 Auto 直接调度同一条寻路命令，Back 也走这条链。** 四张地图上的 8 趟单点都绕障到位。练习场默认、单轴、双轴、回退和同进程重启都走完 16 门与六圈。三桩调参只剩两个原生键。生产 Java 净减 349 行，相关验证净减 123 行。[怎样改第 7 门的速度](examples/TrajectoryGenerator.md#场边想让第-7-门慢一点)和[怎样接一个机构动作](examples/GateEvents.md#交付顺序)有具体代码。

| 检查 | 本次结果 |
| --- | --- |
| 构建和普通测试 | Spotless、构建和 369 项测试通过，机器人 309、仿真库 52、驾驶站 8。无跳过 |
| 整车 SIM | 26 次运行，24 次验收通过。另有[取消组合首轮失败](#取消组合的两次记录)，以及故意写负值让标准成功场景失败的[拒动反例](#写入后实际用了什么)。26 份记录都没有物理接触 |
| 同版 REPLAY | 全部 26 份重算，含以上两份失败日志。30 个关注键共 121,644 条配对记录，未发现控制结果、调度事件内容或时间戳差异。[比较口径](#逐拍回放和周期) |
| 硬件 | 本地用 macOS 桌面仿真和回放。没有部署、操作实车或标定地毯参数。A/B 入口共用，实际时序和可用增益仍需上车确认 |

## 菜单与地图

![2025 驾驶站依次预览两个 Auto，断开清空，重连后再次预览](assets/r18-menu-2025.png)

ff03da99 · 2025。相对源日志 +2.333 s 选中单点，+2.613 s 选三桩，后者因门被占用而未就绪。+2.893 s 驾驶站断开，预览清空。+3.248 s 再选单点。预览期间底盘均为 `Idle`。这是选择实际生效的记录。菜单项目和编号另从 HAL 读取。

| 场地 | 首发、重连与回放均为相同 15 项 | 启动三桩的结果 |
| --- | --- | --- |
| 练习场 | cbf2d80d | 16 门均通行，走法见下图 |
| 2024 | 86e9aba2 | 1c9b31c2 · 第 1、4、5、9、12、13 门禁行 |
| 2025 | ff03da99 | c5a7c779 · 第 4、5、12、13 门禁行 |
| 2026 | 01e4db18 | a464d715 · 第 4、5、12、13 门禁行 |

四份 jar 的两个入口均直接继承 `RobotOpMode`，使用 `@Autonomous`。另有 Teleop 和 12 个 Utility。核对了每场 SIM 的两次驾驶站发布，并在对应日志回放中用 JDB 读取 `DriverStationSim.getOpModeOptions()` 的全部名称与 ID。部署目录、jar 备份和日志内的编辑文件一致，每场的 navgrid 也与所选源图一致。年度三桩均从合法起点出发检查，`FAULT` 当拍退出，原始候选和已交付轨迹均为空，底盘始终 `Idle`。

## 单点与 Back

![练习场单点从中央岛南侧绕过硬柱，目标在右侧绿框内](assets/r18-field-auto.png)

35324aa0 · 从 (5, 4) m 驶向 (15.2, 4) m。图中为启动后约 2.30 s，青线为实际交付的参考。整趟真值最小净距 0.6501 m。年度三场均从 (2.25, 4.05) m 驶向 (7.25, 4.05) m。

下表从命令启动计时。单点收到有效轨迹的当拍就发速。跟偏取最大值，净距按参考和车体真值分别取最小值，停车误差取持稳后的真值最大值。末列是命令活动期间全车周期超过 10 ms 的帧数 / 总帧数及最长周期。

| 场地、入口和试次 | 交付并发速 ms | 完成 s | 跟偏 m | 参考 / 真值净距 m | 停车误差 m | 超周期 · 最长 ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 练习场 Auto · 35324aa0 | 40.824 | 4.566 | 0.0888 | 0.6234 / 0.6501 | 0.0124 | 2/456 · 20.582 |
| 练习场 Back · a97a54bc | 19.885 | 4.856 | 0.0394 | 0.6237 / 0.6493 | 0.0103 | 1/486 · 15.614 |
| 2024 Auto · 812428f6 | 35.000 | 3.610 | 0.0268 | 0.0952 / 0.0930 | 0.0115 | 2/360 · 24.139 |
| 2024 Back · dfe91d2f | 18.354 | 2.957 | 0.0585 | 0.1425 / 0.1390 | 0.0153 | 1/296 · 16.656 |
| 2025 Auto · 58b39615 | 35.233 | 3.152 | 0.0369 | 0.1256 / 0.1187 | 0.0085 | 2/314 · 24.430 |
| 2025 Back · 1bfd82b2 | 20.410 | 3.135 | 0.0532 | 0.1256 / 0.1191 | 0.0087 | 1/314 · 13.852 |
| 2026 Auto · 04d1b7eb | 37.897 | 3.463 | 0.0704 | 0.2512 / 0.2590 | 0.0081 | 2/345 · 26.229 |
| 2026 Back · f35e7039 | 20.729 | 3.408 | 0.0444 | 0.2512 / 0.2571 | 0.0085 | 1/341 · 17.233 |
| 恢复后 Back · f8661634 | 20.025 | 4.730 | 0.0347 | 0.5724 / 0.5649 | 0.0127 | 0/474 · 5.585 |

- f8661634 在 (9.8, 4) m 先因尚未取得精定位而拒动。同进程手动取景、归位后用 Back 到位。153421dd 的红站和未知站均拒动。
- 04139093 在 2026 窄道从 x=3.100 m 行驶至 6.909 m，终点 y=0.639 m，零接触。这次是 Teleop 场地验收。寻路算法能否沿窄道连通，另由 `narrowCorridorKeepsBothSidesAvailableToThePlanner` 核验。
- [负原点测试](../../src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java#L273)把地图与目标整体平移 (−16.125, −3.125) m，移回后三个相位的位姿、速度和总时长一致。`jdeps` 核实寻路四层没有引用本车其他包。

## 写入后实际用了什么

![非默认参数运行时，车在中间桩与右桩之间穿越](assets/r18-field-gate.png)

785ca62c · 启动后约 3.94 s。青线只表示这一停车段的平移参考。日志沿时间累加真值车头的相邻角差，测得 6.0036 圈。门数由 0 走到 16。每趟只登记一对输入，段内建轨完成后下一拍发速。

| 试次 | 平移 / 航向 P | 交付 / 发速 ms | 完成 s | 真值圈数 | 跟偏 m | 参考 / 真值净距 m | 停车误差 m / ° | 超周期 · 最长 ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 默认 · 16527e8e | 5 / 5 | 186.440 / 196.673 | 12.887 | 6.0022 | 0.1055 | 0.1597 / 0.1297 | 0.0078 / 0.798 | 1/1288 · 26.095 |
| 改一轴 · 72876e64 | 5.25 / 5 | 186.215 / 196.125 | 12.727 | 6.0015 | 0.1126 | 0.1597 / 0.1299 | 0.0111 / 0.552 | 1/1272 · 25.548 |
| 改两轴 · 785ca62c | 5.5 / 4.5 | 186.682 / 196.680 | 12.157 | 6.0036 | 0.0871 | 0.1597 / 0.1509 | 0.0139 / 1.296 | 1/1215 · 26.557 |
| 回退 · 1944f0df | 5 / 5 | 188.630 / 198.767 | 12.870 | 6.0019 | 0.1089 | 0.1597 / 0.1083 | 0.0114 / 0.696 | 1/1286 · 27.999 |
| 重启第二趟 · 57661826 | 5 / 5 | 170.740 / 180.373 | 12.980 | 6.0001 | 0.0973 | 0.1597 / 0.1289 | 0.0087 / 0.577 | 0/1299 · 8.614 |

![三桩回放中启动输入、跟随采用值、重算值和第 16 门成功同屏](assets/r18-replay.png)

785ca62c · 左起三对 P 值分别为 `Pathfinding/Feedback`、`RealOutputs/Pathfinding`、`ReplayOutputs/Pathfinding`。图中时间从日志起点算。+3.761 s 启动读到 5.5 / 4.5，+3.958 s 实际跟随和重算都采用这两个数。+15.919 s 通过第 16 门并成功。+16.677 s 重回预览，输出清零。表格只显示字段变化时刻。

- 用本机 `127.0.0.1:5810` 的 NT 客户端向 [两个原生键](../../docs/guidance/tuning.md#三桩在线调参)写值。双轴那趟，`Precise` 在启动前 17.17 ms 才变真，`Ready` 在启动当拍才变真。照常采用非默认值。停车持稳仍要求 100 ms。
- 1944f0df 先写 5.5 / 4.5，启动前回退 5 / 5，发车后再写 5.5 / 5.5。本趟输入与跟随保持 5 / 5。只证明值的采用与回退，单次快慢不足以推荐实车增益。
- 0626fa3b 把平移写为 −1，航向保持 5。原始输入保留 −1 / 5，启动当拍 `FAULT`，没有候选、轨迹或速度输出。原场景期待成功，故 Gradle 如预期报失败。
- 57661826 在第 8 门取消，未交付第 9 门。车头已转 10.59°，禁用后滑行 0.5103 m，实测最小净距 0.1550 m。停稳、手动归位后同进程重新发车，从 0 门走到 16。只是这一次复验，不能据此推断重启成功率。

## 取消组合的两次记录

![实测定位从 VISION 变为 UNAVAILABLE 的同拍，路径退出，底盘转 Idle](assets/r18-fault.png)

9576b67e · 首轮 `pathfind-cancel` **验收失败**。首次启动后 96.03 ms，物理丢时由 0 增至 3 ms，触发 `ArenaChecks.valid`。该指标累计记录物理子步超出每批预算的时间，不能归为寻路耗时。

同一日志后面的 Auto 原本应一直跟随到驾驶站禁用。图中 +15.625 s，此时驾驶站仍开着，最新有效里程计样本年龄从 96.83 ms 增至 106.93 ms，超过 100 ms 时效。`Healthy=false`、`FAULT`、`Idle` 同拍发生。设备未复位，队列无丢样。两处异常相隔约 12 s，未查明触发原因，不认定两者互为因果。

dad0551c · 原命令和参数不变，单独复核一次通过。七段依次覆盖松键、推杆接管、重新按下再松开、锁轮、断连、Teleop 停用和 Auto 停用。无定位失效和物理丢时增长。两份输入回放都复现了当时的退出结果。没有修改保护、模拟时钟或判据。

## 逐拍回放和周期

- 练习场日志用 2025 本地资源重算，年度日志用默认练习场资源重算。回放不接 NT、不建搜索器。用 `scripts/wpilog_query.py replay-compare` 比较，原始差异表包含 26 份控制台文本和 24 份调度事件 JSON。按事件数组原序解析后，只有对象键序不同。
- 再比较实际出现的 30 个控制与状态字段的类型、更新时刻和内容，包括 11,253 条速度请求、626 个调度事件及两轴实际采用值。16 条 `Drive/ModuleTargets` 有浮点尾差，最大 4.44×10⁻¹⁶，低于 10⁻⁹。其余关注字段一致。没有要求重现控制台、仿真真值或运行耗时。
- 26 份日志含失败与反例，驾驶站开启期间 14,373 个全车周期，39 个超过 10 ms。最长 30.576 ms，出现在 2026 菜单切换场景。`FullCycleMS` 涵盖整车。已撤局部计时，无法单独判定寻路同步工作是否小于 10 ms。

**复查环境。** macOS 27.3 arm64，JDK 25.0.4.1，Gradle 9.4.1，MuJoCo 3.11.0，Combat A。按[命令清单](test-plan.md#运行顺序)串行执行，四张图都跑菜单、单点、Back、三桩。上表编号取每次验收目录的短标识。截图来自独立 AdvantageScope 会话，已关闭。原始 WPILOG、比对 CSV、JDB 记录与本地 jar 保留在忽略的 `.trae` 目录，未入库。未操作实车，未合并。

---

以下是此前交付的记录。测试数量、字段和行数按各自版本列出，不计入以上统计。

## 两个 Auto 直接继承 RobotOpMode

**删掉练习父类后，两个入口的调度顺序和控制输出保持一致。** [单点](../../src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java) 38 行，[三桩](../../src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 216 行。两者都先启动 `SuperstructureRoot`，同拍只调度一次 `PathfindToPose`。单点直接使用命令默认增益，只有三桩记录预览就绪时间、发布和读取两项 Tunable。

本次局部复验通过 Spotless、17 项相关测试和 8 次整车 SIM。练习场与 2025 的 jar 都保留两个原生 `@Autonomous`，没有练习父类。首发、重连和回放的 15 个菜单名称与 ID 一致。未部署实车。[四场全量记录](#r17-四场复查)保留在下文。

![单点和三桩依次预览，断线清空，重连后再次选择单点，切到 Teleop 清空](assets/r17-auto-lifecycle.png)

练习场菜单 41962080 · AdvantageScope。+2.458 s 预览单点，+2.728 s 切到三桩，+2.998 s 断线清空。重连后 +3.361 s 回到单点，+3.631 s 切换 Teleop，预览再次清空。全程没有启动寻路。

| 场景与试次 | 本次实测 |
| --- | --- |
| 单点 64318eee | 从 (5, 4) m 出发，4.393 s 完成，停车后最大真值位置误差 0.0123 m |
| 三桩 24cf1f3d、2b430dab | 默认增益 5 / 5 和在线写入的 5.5 / 4.5 都在跟随阶段生效。均过 16 门，真值自转 6.0027、6.0025 圈 |
| 同进程重启 52bc7ad9 | 第 8 门取消，手动归位，再次启动后完成 16 门、6.0007 圈 |
| 站点拒绝 f77b04a7、2025 三桩 6526eb89 | 红站、未知站及 2025 第 4、5、12、13 门禁行，均以 `FAULT` 停车，未发速度请求 |

**同输入对照。** 8 份新日志重算 56,226 条记录。再用新代码重算[删父类前](https://github.com/yuhao1118/frc-2027/commit/721bc7933009d80a5c8d1025612edeaca8ae1a61)的单点、双轴调参、负增益拒绝、重启和 2025 菜单，另有 41,393 条。按[回放口径](#同版回放)比较实际出现的 32 个键，包含 8,553 条速度请求和 238 个调度事件。时间戳、控制值和事件顺序一致。控制台、计算耗时和 JSON 键序另计。

**2025 菜单 9b2be509 有一拍定位失效。** +3.862 s 已在 Teleop，寻路为 `INACTIVE`。最新有效里程计样本距当拍 102.82 ms，超过原 100 ms 限制，底盘同拍 `Idle`，10.338 ms 后健康恢复。把这份新输入交给删父类前的代码重算，失效、停车和恢复发生在完全相同的拍。记录能解释保护为何触发，采样空档的成因仍未确定。

## r17 四场复查

**四场都能选两项 Auto。** 单点 Auto 和手柄 Back 在四场都到达终点。练习场三桩通过 16 门，真值自转 6.0020 圈。三个年度场地均有门点落在禁行格，预览可见，启动后没有发速度请求。实际地图决定结果。

**调参出现两次失败，保留原判据。** 一次在第 12 门后因定位过期停车，另一次跑完后因物理丢时验收失败。关闭取图会话，原参数各单独复核一次，均完成。故障与取图是否有关还不能确定。[失败窗口](#两次试调为什么失败)记录了时序。没有调整保护或门容差。

| 检查 | 本次结果 |
| --- | --- |
| 软件 | macOS、JDK 25。构建、Spotless、SIM 编译通过。机器人 310、仿真库 52、驾驶站与场景检查 8，共 370 项，无跳过。三张年图额外各跑同一组 14 项装配、选图与三桩测试 |
| 整车 SIM | 现有 28 个场景名均有通过记录。共 58 份日志，53 次符合场景判据，2 次常规失败，3 次故意破坏输入让正常场景失败。四场三桩中只有练习场可跑完全程 |
| REPLAY | 58 份同版重算，含失败和故意破坏输入的样本。35 个关注键共 297,026 条配对记录，未见控制分歧。见[比对边界](#同版回放) |
| 实车 | 未部署、未启动实车、未改固件。A/B 只核对软件路径。总线反馈、实际净空和制动距离待现场测量 |

## 驾驶站菜单

四次用 `pathfind-menu` 从 HAL 读首发和重连后的选项。再对每份菜单日志的副本用 JDB 停在首拍 `Robot.robotPeriodic`，读取 `DriverStationSim.getOpModeOptions()`。回放时刻意让本机构建选另一张图。三组名称和 ID 逐场一致，每组 15 项。下面两项始终是 AUTONOMOUS，另有 Teleop，以及响应 3 项、SysId 8 项、轮径 1 项。

| 场地和版型 | 菜单试次 | 三桩试次 | 实际禁行门，从 1 计 |
| --- | --- | --- | --- |
| practice-v3 | 3962efae | 4b88ba5a | 无，16 门通过 |
| 2024 CRESCENDO | a1323fed | f29be74f | 1、4、5、9、12、13 |
| 2025 REEFSCAPE WELDED | 2e303037 | 1b3e105a | 4、5、12、13 |
| 2026 REBUILT WELDED | 923e7c6a | b3ec8839 | 4、5、12、13 |

![2025 两个原生 Auto 都能预览，断站重连后可重新选择](assets/r17-menu.png)

图 1　2025 · 2e303037。AdvantageScope 驾驶站记录，全部截图均以源日志开始为零点。+2.346 s 选中 `practice-pathfind`，+2.626 s 改选 `practice-three-post`。断线清空，+3.270 s 恢复单点。两次预览期间均未启动。表中前面的数值为无效选择注入。HAL 中两个正式练习 ID 分别为 `01ffffffac77f3b0`、`01ffffffd9d84f41`。

![2025 定位合格，三桩从预览进入 FAULT，Drive 保持 Idle](assets/r17-blocked.png)

图 2　2025 · 1b3e105a。+3.310 s 定位合格，启动进入 `EXIT / FAULT`。起点 (2.25, 4.05) m 可通行，按[原图逐门取格](research.md#四张图放入同一门序)得到上表禁行门。三张年图都能预览原文件的 16 门，`RequestId=0`、`Drive/Request=Idle`，未提交搜索或发速。`RouteGoal.validFor` 在命令构造时检查目标与实图，不需要以年号拒绝。2026 上 (1.20, 4) m 本身是禁行格，所以年度反例共用相同的可通行摆位。

## 单点、三桩和 Back

![练习单点从中央岛下方绕过，指向东侧绿色目标框](assets/r17-auto.png)

图 3　42a0ec53 · +5.110 s。练习场从 (5, 4) 到 (15.2, 4) m。此刻真值 (9.894, 1.515) m，跟偏 0.0188 m。青线为本次生成的参考线。单点和 Back 在同一场地使用同一目标和默认起点，年图均从 (2.25, 4.05) 到 (7.25, 4.05) m，初始朝向为 0°。四场八趟均无接触。

![练习场三桩参考曲线和实测车位，车体正在边转边穿过重复路口](assets/r17-three.png)

图 4　4b88ba5a · +9.402 s。三桩从 (1.20, 4) m 接入。截图时已通过第 7 门，真值 (2.963, 4.521) m。全程 12.847 s，第一门接入 0.938 s，真值净距最低 0.1085 m，停车后真值误差最多 0.0086 m、0.706°。累计旋转从连续真值角度展开，终点同向也要转满六圈。

### 删掉方向表后，车还沿正确方向穿门吗

[读入位置](examples/PracticeAuto.md#走一次三桩)沿用容器的一次装配。`ChoreoWaypoints.load` 取点，桩位和相邻点给出行进方向，`RouteGoal.through` 接回既有规划、跟随与过门通知。车头角独立取自编辑点。16 门方向的正负都与原表一致，原先手调 ±6° 的 3、5、7、11、13 门改取几何切线。

整车检查按 1 m 放线格和实际场地速度复核前 15 门，要求进入 0.10 m 且通行方向的速度大于 0.10 m/s，末门单独核停稳。另在每次过门记录前后 0.4 s 内，按顺序取离该放线点最近的真值样本。8 趟完整三桩共 120 次通过，沿目标方向的速度最低 1.971 m/s。最远是 4b88ba5a 的第 11 门，**距放线点 8.97 cm，距离上限只剩 1.03 cm**。这是放线误差，和车体到障碍物的净距分开看。

| 手调过的门 | 3 | 5 | 7 | 11 | 13 |
| --- | ---: | ---: | ---: | ---: | ---: |
| r16 a12d7547 最近距离，cm | 4.61 | 6.27 | 6.00 | 4.15 | 5.92 |
| r17 4b88ba5a 最近距离，cm | 7.84 | 7.22 | 6.20 | 8.97 | 6.64 |
| r17 同拍沿放线方向速度，m/s | 2.183 | 2.070 | 2.151 | 2.155 | 2.243 |

两趟均是默认值，桌面采样时序不同。仅凭这两趟不能推断整体精度变化。8 趟包括改验收前后各一趟、最终默认一趟、两次重启的第二趟、回退及两次独立试调。试调失败的两份日志另列。

### 同进程重启

![第八门后取消，手动归位后第二次启动请求号变为二，门号回到零](assets/r17-restart.png)

图 5　2ff24053 · +9.939 s 第一趟取消，+14.823 s 同进程第二趟从门号 0 启动，截图选中 +15.063 s。请求号 1 → 2，没有交付第一趟的第 9 门。两次复核都按原过程从第 8 门取消，先停车，再手动归位，重新确认定位。第一趟停用后滑行分别为 0.5183、0.5030 m，第二趟分别完成 5.9984、6.0004 圈和 16 门。这两例不能排除[以前的采样间断](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/report.md#同进程三桩重启对照)。

<details>
<summary>逐趟时序、净距和跟随数据</summary>

以 `Result=RUNNING` 为零。首候选取 `Inputs/NewPath`，交付取首条非空 `Trajectory`，首发取 `Drive/Request=Velocity`。直连表示三桩按编辑门序逐段连线，未收到异步候选。同步峰值是寻路主线程一拍内的执行与接收耗时，全车按 10 ms 统计。触发和计数以日志时间为准。单点交付与首发同拍，多圈段交付时停车，下一拍开始跟随。均在原等路 1 s 和总预算 14 s 内。同步峰值和全车超周期分开列，不能据此承诺性能提升。

| 入口和试次 | 首候选 / 交付 / 首发 ms | 同步峰值 ms | 全车超周期帧 / 总帧 · 最长 ms | 总时长 s |
| --- | ---: | ---: | ---: | ---: |
| 练习 Auto 42a0ec53 | 30.75 / 30.75 / 30.75 | 5.388 | 2/467 · 20.656 | 4.675 |
| 练习 Back 08ef4eba | 30.00 / 30.00 / 30.00 | 3.096 | 1/449 · 15.580 | 4.486 |
| 2024 Auto c040ef66 | 33.73 / 33.73 / 33.73 | 4.747 | 2/295 · 23.365 | 2.960 |
| 2024 Back 33f77dc0 | 19.37 / 19.37 / 19.37 | 2.601 | 1/345 · 15.966 | 3.448 |
| 2025 Auto 54d50998 | 33.13 / 33.13 / 33.13 | 4.652 | 2/315 · 22.718 | 3.158 |
| 2025 Back 8e8d06fc | 10.09 / 10.09 / 10.09 | 2.427 | 2/349 · 14.392 | 3.490 |
| 2026 Auto 0def4c6f | 32.92 / 32.92 / 32.92 | 4.757 | 2/345 · 22.616 | 3.459 |
| 2026 Back 12942532 | 19.99 / 19.99 / 19.99 | 2.308 | 1/346 · 15.531 | 3.456 |
| 偏置 A 688909d5 | 38.55 / 38.55 / 38.55 | 4.711 | 1/432 · 18.099 | 4.319 |
| 偏置 B 862cb5a1 | 31.08 / 31.08 / 31.08 | 5.322 | 1/478 · 20.222 | 4.781 |
| 取景后 Back 1e9e9834 | 20.02 / 20.02 / 20.02 | 3.996 | 0/473 · 5.364 | 4.720 |
| 三桩 4b88ba5a | 直连 / 187.62 / 198.15 | 5.565 | 1/1284 · 27.231 | 12.847 |
| 重启第 2 趟 2ff24053 | 直连 / 170.01 / 180.02 | 4.650 | 0/1307 · 7.660 | 13.059 |
| 再测重启第 2 趟 48c7374c | 直连 / 169.85 / 180.73 | 4.005 | 0/1256 · 6.757 | 12.550 |
| 双轴复核 3d672472 | 直连 / 185.59 / 195.84 | 6.393 | 1/1216 · 25.336 | 12.166 |
| 单轴复核 67a43937 | 直连 / 179.77 / 190.55 | 4.781 | 1/1256 · 19.234 | 12.560 |
| 回退 0c9a8d9b | 直连 / 188.67 / 198.52 | 5.576 | 1/1280 · 27.829 | 12.809 |

偏置 A 从 (4.65, 3.65, −10°) 出发，B 从 (5.35, 4.35, 10°) 出发。取景后 Back 先从 (9.8, 4, 0°) 验证未定位拒绝。其余坐标见上文。净距按[独立几何](../../src/simtest/java/frc/robot/course/PathClearance.java)从障碍物到车体外接圆计算，下限 0.05 m。跟偏指跟随期位置误差，限值 0.25 m。停车误差取停稳观察期最大真值。

| 入口 | 建轨 / 参考 / 真值最小净距 m | 最大跟偏 m | 停车 m / ° | 接触 |
| --- | ---: | ---: | ---: | ---: |
| 练习 Auto | 0.6233 / 0.6234 / 0.6415 | 0.1234 | 0.0114 / 0.014 | 0 |
| 练习 Back | 0.6235 / 0.6236 / 0.6335 | 0.0617 | 0.0097 / 0.011 | 0 |
| 2024 Auto | 0.1426 / 0.1420 / 0.1391 | 0.0566 | 0.0116 / 0.005 | 0 |
| 2024 Back | 0.1426 / 0.1425 / 0.1398 | 0.0557 | 0.0117 / 0.003 | 0 |
| 2025 Auto | 0.1256 / 0.1256 / 0.1156 | 0.0402 | 0.0114 / 0.033 | 0 |
| 2025 Back | 0.1256 / 0.1256 / 0.1128 | 0.0795 | 0.0103 / 0.017 | 0 |
| 2026 Auto | 0.2512 / 0.2512 / 0.2575 | 0.0535 | 0.0099 / 0.005 | 0 |
| 2026 Back | 0.2512 / 0.2512 / 0.2618 | 0.0636 | 0.0120 / 0.005 | 0 |
| 偏置 A | 0.6234 / 0.6237 / 0.6347 | 0.0616 | 0.0134 / 0.027 | 0 |
| 偏置 B | 0.6234 / 0.6236 / 0.6485 | 0.0563 | 0.0112 / 0.015 | 0 |
| 取景后 Back | 0.5718 / 0.5718 / 0.5626 | 0.0421 | 0.0066 / 0.008 | 0 |
| 三桩 | 0.1597 / 0.1597 / 0.1085 | 0.1081 | 0.0086 / 0.706 | 0 |
| 重启第 2 趟 | 0.1597 / 0.1597 / 0.1265 | 0.1278 | 0.0082 / 0.055 | 0 |
| 再测重启第 2 趟 | 0.1597 / 0.1597 / 0.1399 | 0.0990 | 0.0099 / 0.710 | 0 |
| 双轴复核 | 0.1597 / 0.1597 / 0.1498 | 0.1060 | 0.0137 / 1.282 | 0 |
| 单轴复核 | 0.1597 / 0.1597 / 0.1347 | 0.0914 | 0.0101 / 1.055 | 0 |
| 回退 | 0.1597 / 0.1597 / 0.1179 | 0.1044 | 0.0105 / 0.569 | 0 |

2026 窄道 8388979f 单独走 `arena-passage`，沿 y=0.640 m 从 x=3.100 到 6.906 m，412 帧，4.128 s。按保险杠轮廓测得距侧边最小 0.18895 m，按外接圆算只有 0.00258 m，最大横偏 0.00021 m，零接触。全车 1 帧超过 10 ms，峰值 17.152 ms。这条场地通道是驾驶试验，没有路径搜索和轨迹交付。不能套用寻路净距判据。是否扩大原图见[实测输入对照](research.md#原生搜索负责到哪里)。

</details>

## 在线调参与回退

按原生 [Tunable](examples/TunableDouble.md) 流程用独占本机 NT4 写 `/Tunables/ThreePost/{KpXy,KpHeading}/tune`。检查 `/value` 回显，在启动前由现有预览达到稳定。启动读取 `Pathfinding/Feedback`，首个跟随拍开始核对 `Pathfinding/KpXy` 和 `KpHeading`，对照到停车。输入不加 ±5% 或单轴限制。现场由人决定何时启动。

| 输入与试次 | 跟随器采用的 XY / 航向 | 真值结果 |
| --- | ---: | --- |
| 原值 4b88ba5a | 5 / 5 | 6.0020 圈 |
| 两项同改 3d672472 | 5.5 / 4.5 | 6.0036 圈 |
| 只改 XY 67a43937 | 5.25 / 5 | 6.0029 圈 |
| 先写 5.5 / 4.5，再回到 5 / 5，0c9a8d9b | 5 / 5 | 启动后再次回显 5.5 / 5.5，本趟继续使用启动值，6.0016 圈 |
| 非正输入 ea9dfdc5 | −1 / 5 已回显，拒绝采用 | 0 次规划，`FAULT`，只有 `Idle` |

![从首个跟随拍起采用 5.5 和 4.5，门号到 16，结果 SUCCESS](assets/r17-gains.png)

图 6　3d672472 · +4.125 s 开始采用改值，+16.095 s 完成 16 门。证明软件能采用、记录和回退。没有据此推荐实车参数。

### 两次试调为什么失败

![第十二门后定位过期与停车同拍，之后物理记录丢时](assets/r17-fault.png)

图 7　daa40a2b · 双轴 5.5 / 4.5。+13.239 s 第 12 门后，最近有效里程计样本从上一拍的 89.17 ms 老化到 102.17 ms。超过原 100 ms 限制，`Healthy=false`、`FAULT` 和 `Idle` 同拍出现。+13.898 s 才记录物理丢时 2 ms。约 678 ms 后健康恢复，未自行续跑。没有设备复位、断连或队列丢样增长。日志不能证明物理丢时先于定位失效。

81befb4b · 单轴 5.25 / 5。启动 5.088 s 后物理丢时增加 6 ms，健康始终为真，门号 16、`SUCCESS`。现有 [ArenaChecks](../../src/simtest/java/frc/robot/drive/ArenaChecks.java) 要求活动期丢时不增加，整车验收仍失败。[物理步进](../../simulation/robots/combat-a/java/combata/world/PhysicsLoop.java) 每步 1 ms，单次最多补 20 步，[StepClock](../../simulation/core/src/main/java/org/frcsim/physics/StepClock.java) 单列超预算时间。

两次试调期间取图会话在运行，第一趟期间启动了图形程序。关闭本任务的图形会话，两组各独立复核一次得到表中结果。两次复核无采样失效和物理丢时增长。没有测出触发因素或故障率。仍应关注现场采样节奏与第 11 门实际偏差。

## 底盘、定位与其余场景

从 [PathfindToPose.run](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) 看一趟，从 [Drive.runVelocity](../../src/main/java/frc/robot/subsystems/drive/Drive.java) 看一拍。两个 Auto、Back 继续共用地图、门控、速度出口与取消停车。`awaitRoute` 和 `follow` 直接写出 `cycle.yield()`，外层只在多圈段有额外交接拍。没有协程循环豁免。用 `jdeps` 查编译产物，`pathplanning` 没有指向包外 `frc.robot` 类的依赖。静态走读中，等路到退出只需打开一个命令文件，改第 7 门限速只看 Choreo 的区间约束，换目标来源无需阅读跟随公式。没有测量队员盲读耗时。

| 场景与试次 | 结果 |
| --- | --- |
| 取消 5598f175、驾驶 f8406777 | 7 趟覆盖松开、摇杆接管、再按、锁轮、断连、Teleop 与 Auto 停用。接管返回 `MANUAL_OVERRIDE`，其余由调度器取消。手动驾驶另核重按和断连 |
| ed65c852、b54b89cb、1e9e9834 | 红站与未知站拒绝，禁行起点拒绝。柱前未定位时不出发，手动取景后按 Back 完成 |
| 定角 539ab6e5、前进 7ddf8872、后退 1b3caa7f | 定角耗时 2.237 s。前后行程 +1.9943 / −1.9936 m，稳速 1.32 / 1.33 s。三次最旧闭环反馈分别为 9.3、7.6、10.4 ms。行走与转向 SysId 中断 c21198c9、25dfbea1 都停止 |
| 视觉 82ca5ad8、电梯 7bee8349 | 前进、倒车的定位误差 P95 为 0.0470 m / 0.0132°，错误许可 0 s。右前 69 帧均无解，左前与后方分别接纳 50 / 68 帧。电梯上、下分别到 1.1009、0.2010 m |
| 供电 b96700ac、34ff6840 | 低压试验母线最低 10.198 V。0.240 s 进入 CRITICAL，0.290 s 全部限流确认。5.034 s 恢复 NORMAL。驾驶切换供电用例通过 |
| 耐久 998688ae | 物理 60.760 s，12,156 批更新。无丢时、无队列丢样、健康未中断。主循环 P95 3.271 ms，最大 23.092 ms，超过 10 ms 共 3 帧 |
| 其余整车 | 光学 5891956f、抓地 cb2976f3、接触 a35852ec、场地 9cef94bf、坡道 906d4bb1、北区 d517508b、巡场 33972d0b 均通过原场景判据。坡道四梁最小间隙 22.19 mm |

[Phoenix 接口](../../src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java) 撤掉八台电机上电后逐项读回增益和 `setupVerified`。保留真实设备错误、双电压、复位锁存、限流基线和动态反馈检查。响应场地限制只作用于独立调车。普通测试覆盖配置副本、断连、复位、跟随、超时、轮径坏样本、辅助接管及负坐标平移。轮径验证以 `sampleRawValid=false` 注入无效样本，未在原生厂商仿真逐一制造非有限值、16 ms 错时和缺失的原始信号。真车配置是否完全写入仍需设备侧核对。

[正赛过门动作](examples/GateEvents.md)仍通过 `onGatePassed` 在确认实测过门的那一拍通知。普通测试覆盖预览和提前取消不请求、已运行的根图只收到一次上升请求，以及跨停车段按顺序通知。两条练习路线均未绑定机构动作。

## 构建、选图与故障注入

[构建入口](../../build.gradle)在 `stageDeploy` 只同步本次地图、许可和同一个 `practice-three-post.traj`。四个 jar 均有两个 Auto，编辑文件有 16 个点、0 个求解样本。已将源图、定义、部署目录、包内原图和备份逐字比对。只有练习包带 14 张训练标签。另在年度部署目录放入无关文件，重新同步后输出与 jar 均无残留。未配置的 `world=2027` 在构建准备时按预期报错。

| 单独改变的输入 | 实际行为 |
| --- | --- |
| 临时副本默认值为 2025，不传 `-Pworld`，12cb2bfe | jar 与 SIM 同选 Welded，单点 3.508 s 完成，真值净距 0.1128 m。首帧物理队列已溢出 496 个样本、队列丢样 1,114，均发生在驾驶站启动之前，活动期未增加。不能用该趟证明冷启动无积压 |
| 以 2024 原图替换 2025 部署图，38a79dd1 | 原本要发车的验收脚本等待超时。日志为 `MapReady=false`、`PREVIEW`，驾驶站未启动，零请求，`Idle` |
| 同样替换练习部署图，921616d8 | 寻路不可用，Teleop 仍完成，定位精度许可有效 |
| 只移走运行目录中的三桩文件 | 8cb3548f 单点通过，2095897f 三桩预览 0 门，`RequestId=0`，`FAULT / Idle`。完整路线验收按预期失败 |

另一个故意破坏输入的反例为负增益 ea9dfdc5。上表故意缺文件的两份日志均记录了读取失败，其余 56 份均能从 `Pathfinding/Editor` 取出和源文件完全一致的一份文本。全批 57 份启动过的日志中，活动期只有上述两次调参出现健康中断或物理丢时增长。独立注入使用临时副本，只在模拟损坏部署文件时跳过 `stageDeploy`，没有触及机器人或仓库源图。

## 同版回放

![左侧原始门号和结果、右侧回放门号和结果同步到第十六门](assets/r17-replay.png)

图 8　4b88ba5a · +16.799 s 原始与重算均为 `16 / SUCCESS`，+17.567 s 均清空。所有练习场记录在选定 2025 的构建下回放，所有年图记录在默认练习场构建下回放。输入使用同版本的记录，包含坏地图、缺文件、负增益与两次试调失败。

- 对实际出现的 35 个键逐项核类型、时间戳序列与值，含 27,924 条速度请求、1,062 个调度事件。26 条 `Drive/ModuleTargets` 存在浮点尾差，最大 4.44×10⁻¹⁶，低于 10⁻⁹。其他选定字段一致。调度事件按 JSON 内容和原数组顺序核对。
- 标准 `replay-compare` 的差异表涉及控制台 58 份、调度事件 JSON 键序 45 份、`StepMs` 32 份、`ReceiveMs` 14 份。运行耗时单列。仿真物理真值、告警等没有重算对端的输出不计为通过。回放证明给定输入的控制一致性，无法验证采样能否持续稳定。

<details>
<summary>35 个键和复现入口</summary>

| 输出组 | 比较项 |
| --- | --- |
| Scheduler、Response、SysId | Events、Result、RequestedVolts、Steer |
| RobotState/Pose | FusedPose、OdometryOnly、Precise、Healthy、Quality |
| Drive | AcceptedVision、RejectedSamples、Request、RequestedVelocity、ExecutableVelocity、ModuleTargets、ForceXNewtons、ForceYNewtons |
| Pathfinding | Stage、Result、Passed、RequestId、KpXy、KpHeading、Phase、Name、Source、TargetPose、Trajectory、GoalPose、Waypoints、MapReady、Ready、ErrorMeters、ReferenceSpeedMps、Interval |

在仓库根目录执行。Gradle 9.4.1、Eclipse Adoptium 25.0.4.1、macOS 27.3 arm64，MuJoCo 3.11.0，Combat A，蓝站，默认种子 6766。故障与站点反例按场景改变输入。原始 WPILOG、JDB 记录、临时副本、CLI 输出和统计留在 Git 之外。试次使用运行目录 UUID 的首段，名称和参数见[测试矩阵](test-plan.md#运行顺序)。无实车部署或远端删除操作。

```sh
./gradlew --offline --max-workers=2 :test --rerun :simulation:test --rerun \
  :simChecks --rerun build spotlessCheck :simtestClasses :stageDeploy \
  -PtestTier=withSpecial --continue
./gradlew :jar :stageDeploy :simAcceptance -Pworld=2025 -Pscenario=pathfind-auto
./gradlew :simAcceptance -Pworld=2025 -Pscenario=pathfind-three-post
./gradlew :simAcceptance -Pscenario=pathfind-three-post
./gradlew :simAcceptance -Pscenario=restart
# SOURCE 是刚输出的练习场源日志绝对路径。结束 SIM 后再回放。
AKIT_LOG_PATH="$SOURCE" ./gradlew run -Pworld=2025
# 用项目环境中的 Python 和刚生成的回放文件。
python3 scripts/wpilog_query.py replay-compare "$REPLAY" --out /tmp/pathfinding-replay.csv
```

`ascope 0.4.0` 可读 `training.json` 和 `auto.json`，截图用本次验收日志与独立图形会话。旧版 `drive.json`、`vision.json` 改了目标键。27 版 CLI 对改前与改后两个 4.x 布局都在第一个 3D 页报 `INVALID_LAYOUT`。只查了文件和信号绑定，未验证这两页的打开和交互。

</details>

## 实施中保留的证据

- r17 先在原有过门判据下验证 4a582a37，16 门、6.0029 圈。验收改从编辑文件读取点序后 adf0a8d7 完成 6.0028 圈。首次编译时修正一个测试内的同名局部变量。2025 预检 91220f96、4a3dc4e3 与正式菜单和禁行结果一致。这四份包含在 58 份中。
- r16 中间版共 68 份，64 次符合判据，3 次故意破坏输入，1 次重启脚本失败。31a6e0b3 已在第 8 门取消并停车，11.206 ms 后预览清空结果。原脚本同时等取消标记和机械静止，错过了取消拍。驾驶脚本改等健康定位、平移低于 0.10 m/s、角速度低于 0.12 rad/s 后再归位。中断、取消和停车仍由当次日志逐拍断言。e2451c0b、0b9b105a 复查通过。没有修改控制器的停车判定。
- r16 耐久 98a63a80 中，样本年龄两次达到 107.11 和 107.62 ms，定位失效约 170 和 10 ms，车当时处于 `Idle`。冷启动 a523a4ec 在启动前也有队列积压。r16 的 68 份同版重算共 321,049 条配对记录，未见控制分歧。端口尚在释放或临时副本缺 Git 信息的 9 次启动未取得日志，修正环境后再验。这些都单列，不并入 r17。
- [代码与实测对照](https://github.com/yuhao1118/frc-2027/blob/ae5e3ffca97e4ca0537e7f6f240eaecaeb99b170/specs/20261227-code-readability/plan.md#文件预算和命名)按 r14 至 r17 列出每个受影响文件。下方保留 r14 的同进程重启、倒车及 main 对照，旧命令只适用于对应版本。

<details>
<summary>r14 原始报告和同进程重启对照</summary>

## r14 从练习 Auto 到轮组输出

2026-12-28 · Full r14 · [PR #32 草稿](https://github.com/yuhao1118/frc-2027/pull/32) · [逐文件变化](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/plan.md#文件预算和命名) · [走读与验收矩阵](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/test-plan.md) · [r10 原始报告](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/report.md)

**两个 Auto、Back 和六圈三桩都走通了。底盘反馈仍有间歇性中断。** r14 的常规倒车响应两次因里程计输入过期停车，同进程重启也有一次中断。下文保留这些失败。用 main 的估计器读取同样的轮组输入，12,778 拍健康判断一致。还不能确定哪一层造成了采样间断，也不能断言发生频率不受改动影响。

| 检查 | 结果 | 边界 |
| --- | --- | --- |
| 本机普通测试 | 机器人 318、物理 52、驾驶站与场景检查 8，均通过 | macOS 桌面 JDK 25，另跑构建、Spotless、场景编译和本地打包 |
| r14 整车 SIM | 21 个场景名，48 份有日志的运行。43 次常规通过、3 次常规失败、1 次负值按预期拒绝、1 次附带 JFR 的诊断通过 | 含开发中与调整后两批。诊断单列。未将 r10 全量 30 项的结果算入本版 |
| REPLAY | 48 份在本轮最终代码重算，含失败与反例。24 个关注字段按各自出现时间核对 | 161,758 条配对记录，38 条存在浮点尾差，未发现状态、事件或时刻错配 |
| 实车 | 未部署、未启动或操作实车 | 两车型仅核对装配与软件路径，未测真实总线时序、定位精度、制动或响应 |

## 从哪个文件读起

[改前与改后](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/plan.md#生产文件)按复审开始时的 PR 计算，生产范围含相邻未改动的库文件。主代码 34 → 32 份，6,828 → 5,502 行。普通测试与夹具减少 794 行，整车场景减少 10 行。行数只是变动范围。以下是按任务走读的结果，没有新队员盲读计时。

| 场边问题 | 现在的决定处 | 不必先理解的细节 |
| --- | --- | --- |
| 为什么本拍没有发速 | [PathfindToPose](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/examples/PathfindToPose.md) 一个文件可以从 `run` 读到等路、跟随、过门、退出和停车 | 搜索与曲线构造、错误码对译、日志原因表 |
| 改速度或反馈 | [Choreo 编辑点的区间上限](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/examples/TrajectoryGenerator.md)和[三桩两个反馈值](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/examples/TunableDouble.md)分别修改 | 调增益无需进入建轨器，改区间无需改命令 |
| 比赛要在第 3 门请求电梯 | [过门事件](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/examples/GateEvents.md)由 Auto 注册，实测通过才交付。根图处理机构请求 | 无需引入固定轨迹时钟或库内动作表。提前取消为零请求，测试中真实根图只收到一次请求，未测试机构到位 |
| 新增一个位置来源 | [入口](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/examples/PracticeAuto.md)提供 `RouteGoal.toPose` 或 `through` | 三种实时参考共用 `GatedTrajectoryFollower.step → Drive.runVelocity` |
| 定位为何不可用 | [底盘数据流](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/plan.md#底盘怎样减掉两次转手)把 `Healthy` 和 `Precise` 分开看 | 无需在两个历史缓存和两种快照之间来回核对 |

## r14 驾驶站菜单

完整练习场重新连接后，实际 HAL 菜单列出了两个 `AUTONOMOUS`、一个 Teleop、12 个 Utility。第一个 Auto 为 `practice-pathfind`，ID `01ffffffac77f3b0`。第二个为 `practice-three-post`，ID `01ffffffd9d84f41`。两者使用原生 `@Autonomous`。旧 Utility ID 不再有效。

![重连后由驾驶站仿真 API 返回的两个自动入口与其他调车项](assets/practice-menu.png)

图 1　`pathfind-menu` · 64c70fd5，+4.169 s。AdvantageScope 中显示的是 `DriverStationSim.getOpModeOptions()` 现场输出到日志的菜单，未拍摄实体驾驶站。为避开启动阶段的本机路径，用 WPILib 从 +4.15 s 起仅保留时间戳和原始控制台记录。11 条文本与时间均已同源日志逐项核对。启动和重连两次的断言由整车场景执行。

| 选图 | 启动和重连 | 单点 Auto | Teleop 的 Back |
| --- | --- | --- | --- |
| 完整练习场 | 64c70fd5，两个 Auto | 07094cca | 31360e05 |
| 短程 | e664e5bc，一个 Auto | e12ad669 | 24d22cd9 |
| 2024 | 731c2486，一个 Auto | 6908fe3c | 2050f362 |
| 2025 | 4ea4c534，一个 Auto | 8631bbc0 | 1ec051c4 |
| 2026 | 0d97ff57，一个 Auto | fcfc8238 | 3a43db6d |

表内各项通过。年度场地均从 (2.25, 4.05, 0°) 开始。额外五次偏移摆位也通过，完整练习场 84ee8d5b、c58c0b60，短程 eace1f96、020788ed、2445495f。短程只表示选图。距离 ≤0.40 m 时的 Nearby、短线穿角和漂移由 [PathfindToPoseTest](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java) 单独验证。负原点见[地图平移](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/test-plan.md#把同一张地图平移一次)。

## r14 单点、三桩和 Back

以下取底盘目标接续调整后的三个完整样本。时间均相对源日志起点。最大跟随误差、最小真值净距和停车后最大真值误差取自整段判读，图中一帧只用于认路线。车上用估计值控制，物理真值只作验收。

| 任务与试次 | 开始 → 退出 s | 最大跟随误差 m | 最小真值净距 m | 停车后最大位置 / 航向误差 |
| --- | --- | ---: | ---: | --- |
| 单点 07094cca | 3.621 → 8.000 | 0.0326 | 0.6314 | 0.0070 m / 0.024° |
| 三桩 57afc655 | 4.440 → 16.950 | 0.1032 | 0.1372 | 0.0107 m / 0.862° |
| Back 31360e05 | 10.202 → 14.952 | 0.0474 | 0.5630 | 0.0090 m / 0.047° |

![单点由实时求出的参考线绕开南柱](assets/single-goal.png)

图 2　07094cca · +5.918 s。从 (5, 4, 0°) 去 (15.2, 4) m。蓝车位于南柱外侧，蓝绿色为 `Auto/Trajectory` 参考，最近对象为 SouthPost。规划 0.035 s，整趟 4.380 s。Back 从 (9.8, 4, 0°) 接入同一个命令，最近对象为中央岛。

![实时三桩第八门后的真实车位和绕桩参考](assets/three-post.png)

图 3　57afc655 · +10.748 s。+10.400 s 通过第 8 门。起点 (1.20, 4.00, 0°)，接入 0.940 s，连续变向与停车 11.570 s。要求 16 门、六圈，实测 16 门、累计真值自转 6.0024 圈，最近为 x = 4 m 的软桩。停稳要求同时检查 3 cm、1.5°、0.10 m/s、0.12 rad/s，连续保持 0.10 s。

| 时序 | 单点 | 三桩 | Back |
| --- | ---: | ---: | ---: |
| 寻路主线程同步段最长 ms | 4.637 | 6.550 | 2.216 |
| 整车超过 10 ms 的周期 | 2 / 437 | 1 / 1,250 | 0 / 476 |
| 整车最长周期 ms | 23.822 | 28.674 | 4.094 |

整车仍有超周期。表中同步段不含协程挂起，不能据此推断实车实时性。初批单点 3c037a26、三桩 b47e3aa0、Back a9c4d113 亦通过。随后让停车后的下一次请求直接从实测轮速接续，把测试替身的速度回推移回夹具，复核了表中三项以及重启和倒车。

## r14 在线调参与回退

在 NT 写现有 `Tunable`，仍从 `practice-three-post` 启动。验收读取 `Pathfinding/KpXy` 与 `KpHeading` 的采用值。专用试验菜单、申请回执、评分和对改动项数或比例的限制均已撤销。

| 试次 | 现场操作 | 观察到的行为 |
| --- | --- | --- |
| 60ad4212 | 外部 NT 客户端第一次调用了错误的 Python 方法名，没写进去 | 实际沿用 (5, 5)，6.0027 圈。只算默认值运行 |
| d75de1f6 | 同时写入 (5.5, 4.5) | +4.368 s 启动，+4.564 s 开始采用，+17.364 s 成功。16 门、6.0005 圈，停车后最大 0.0090 m / 0.174° |
| 73fedd24 | 写入 (−0.25, 5) | +4.381 s `FAULT`，Drive 保持 `Idle`，没有规划。原成功场景按设计报失败，单列为反例 |
| 90f8f1d1 | (5, 5) → (5.5, 5) → (5, 5)，回退后再启动 | 实际采用 (5, 5)，16 门、6.0026 圈，停车后最大 0.0085 m / 0.931° |

![三桩跟随期间的两项实际反馈增益与通过门数](assets/feedback.png)

图 4　d75de1f6 · +12.800 s。蓝线 5.5，橙线 4.5，绿色已过 11 门。改值和回退只确认软件接受、使用和记录。普通测试覆盖两个轴单独修改时的纠偏和跨停车段不重读。非有限值、键冲突与关闭时释放的代码另行走读，未在本批整车注入。单轴 NT 试跑见 [r10 记录](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/report.md#三在线试调与回退)。未以一次行程评定最佳增益。回退前曾遇端口 5810 尚在释放，未启动仿真，待端口空闲后运行 90f8f1d1。

## 同进程三桩重启对照

**明确排除的是旧进度沿用。** 在看过的第二次启动中，请求号切到 2，门数从 0 重新开始。失败点在正常推进或尚未启动的第一趟。对照采用相同的练习场、蓝方、初始位置、增益与视觉设置，视频流关闭，视觉测量保留。原版同名场景走固定路线，因此用原三桩加[同一套驾驶站步骤](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/tasks.md#怎样复现对照)。

| 阶段 | 运行 | 实际观察 |
| --- | --- | --- |
| main，旧对照 | 6b6eb170、dfaac4cd | 2/2 完成，第二趟最大采样间隔 31.294、46.367 ms |
| r10，原 Utility | e24d3116、cd6621f3、9f11cf45、1eadef08、47d22f74、bb01d296 | 3/6 完成。一次未进第二趟，最后两次分别在 5 门和 0 门退出。保留[原始逐次表](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/report.md#同进程三桩重启对照) |
| r11，恢复原生 Auto | 995be415 | +10.108 s 第一趟过 7 门后停止。年龄 102.433 ms，相邻间隔 126.521 ms |
| r13，精简路径后 | 63c1c4e4 | 第二趟完成 16 门、6.0013 圈。两趟之间停用时也有 221.955 ms 间断，重新启动前已恢复 |
| r14，底盘首批 | 01b89108 | +10.419 s 第一趟取消。+15.320 s 第二趟从 0 门开始。+18.450 s 过 3 门后 `FAULT`，同拍 `Idle` |
| r14，接续调整后 | a2099e8e | +10.436 s 第 8 门后取消，+15.289 s 第二趟重置计数，+27.918 s 完成 16 门、6.0023 圈 |

![本轮同一 JVM 内第一趟在第 8 门取消，第二趟由 0 走至 16](assets/three-post-restart.png)

图 5　a2099e8e · +3.2 至 28.75 s。青线为过门数，橙线为请求号。第一次停止发速后模型仍滑行 0.5099 m，人工归位后重新精定位。+21.9 s 第二趟再次经过第 8 门。最后停车后最大真值误差 0.0132 m / 1.262°。归位期间没有重置物理模型或借定位重置挪车。

**01b89108 为什么退出。** `SuccessfulDaqs` 从 1795 变 1796 前，最新采样距当前已 107.296 ms。相邻有效时间戳 1089818.072210229 → 1089818.190911229 s，相隔 118.701 ms。窗口内主循环最长 1.815 ms。`Healthy` 在 +18.470 s 恢复，原任务没有自动重新发速。

<details>
<summary>展开看历史原版、r10 重启和原版单趟的三张原始截图</summary>

![main 重启时第二个请求从零走到第 16 门](assets/main-restart.png)

历史图 A　main · 6b6eb170。+10.690 s 取消，+15.499 s 从 0 重新启动，+28.019 s 完成 16 门、6.0011 圈。

![r10 第二次起步确实归零，经过 5 门后因定位不足停车](assets/restart-fault.png)

历史图 B　r10 · 47d22f74。+15.262 s 第二次从 0 门开始，+19.572 s 停车。两次有效采样相隔 101.657 ms，退出拍样本年龄只有 3.571 ms。另一趟 bb01d296 的间隔为 108.595 ms，年龄 1.056 ms。

![main 单趟运行在新的里程计帧到达时失去精定位](assets/main-odometry-gap.png)

历史图 C　main · a0e04068。单次三桩 +11.129 s，DAQ 从 1052 增到 1053，相邻采样间隔 108.701 ms。最新样本已到，精定位仍因历史中断失效。这一例只用于核实故障机制，不加入 2/2 的重启统计。

</details>

[估计器](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java)同时检查两个不同的问题。最新采样年龄达到 100 ms 时，`Healthy` 会下降。相邻样本间隔达到 100 ms 时，即便新样本已经到了，精定位仍可能因历史断开而撤销。原版和当前版均保留这两项判断。

## 两次倒车为什么停

| 版本与运行 | 倒车结果 | 相邻有效样本间隔 / 退出时年龄 | 退出窗口观察 |
| --- | --- | --- | --- |
| r14 · ddef82ef | +5.248 s 反馈故障停车 | 279.664 / 103.685 ms | DAQ 480 → 481，主循环最高 3.310 ms。32 个被跟踪的设备信号均正常，年龄最大 5.847 ms |
| r14 · 8d86073f | +4.532 s 同类故障停车 | 151.705 / 108.121 ms | DAQ 403 → 405，主循环最高 3.787 ms。32 个设备信号均正常，年龄最大 3.749 ms |
| main · ed106f7e | 完成 −1.9991 m | 行驶中未触发过期 | 启动前已有物理溢出 1,000 步、队列掉样 1,099，行驶中未增长。只能作为有限对照 |
| main · bb522f08，附 JFR | 完成 −1.9942 m | 运行期间 DAQ 最大间隔 33.710 ms | 稳速 1.32 s |
| r14 · 82fab12d，附 JFR | 完成 −1.9937 m | 运行期间 DAQ 最大间隔 25.048 ms | 稳速 1.32 s |

![倒车时原生采样停在 480，反馈失效，底盘转为 Idle](assets/reverse-gap.png)

图 6　ddef82ef · +4.91 至 5.62 s。+5.284 s 青线 `SuccessfulDaqs` 仍为 480，橙线 `FullCycleMS` 约 2.097 ms。下方在 +5.248 s 已由 `VISION` 转成 `UNAVAILABLE`，响应由 `RUNNING` 转为 `FEEDBACK_FAULT`，运动请求由 `Velocity` 转为 `Idle`。设备状态信号仍在更新，无法替代缺失的整组里程计时间戳。

- **来源有多早。** [之前的倒车记录](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261225-navigation-followup/report.md)中 714b2b23 也出现约 103.7 ms 的年龄。把先前成功的 r10 倒车 bd6e5a55 输入当前版本，保留 −1.9936 m 对应的响应，15 个字段 2,341 条完全吻合。跨版只核查这批共同字段。
- **原版如何处理同一批输入。** 在 main 的 `a7a0a66` 临时工作区仅接入只读测试，恢复轮组数据与日志时钟。对照 01b89108、ddef82ef、b47e3aa0、63c1c4e4、bbbcec42、8d86073f、a2099e8e、d75de1f6、ed106f7e，原估计器判断的 `Healthy` 与记录在 12,778 拍中相差 0 拍。这个实验不含相机，不能推演原车在另一时刻的采样表现。
- **为什么到此停止重复跑。** 只额外做了一对相同配置的 JFR 诊断。两趟都未重现，最长 GC 暂停阶段分别约 0.0113 和 0.0105 ms，未观察到可解释先前间断的 Java 监视器阻塞。JFR 改变了观测条件。不能把这对成功当作前两次失败已经修复，也不能据此归因于 OS、Java 或厂商。保留 100 ms 保护，未增加重试、容忍帧或强制续跑。

## r14 底盘、定位与其余场景

[6328 同版模板和本车差异](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/research.md#底盘从哪个模板学)用于决定数据流。轮组按原采样时间送进 WPILib，校验曝光所需的历史只留一份。`DrivePoseEstimator.current()` 直接返回 `PoseState.Snapshot`。确认阈值保持原值，多标签至少 5 帧并持续 0.30 s，优质单标签至少 15 帧并持续 0.80 s，任一序列的最大间隔 0.12 s。辅助解不能单独解锁。

驱动和转向保留 Voltage 与原有 FOC。撤掉当前没有可运行配置的 TorqueCurrentFOC 闭环和审批预设。重新启用这项能力将需要真实标定与重新接入。未撤去电流测量、供电与定子限流、轮力、复位锁存或反馈停车。`Drive.robotConfig` 是电机模型的唯一调用方，直接在这里构造，回放无需从 Phoenix 硬件 IO 取模型。

| 已运行项目 | 记录 | 验收观察 |
| --- | --- | --- |
| 取消、拒绝、禁行、失视与人工驾驶 | a5cdc1fa、b4a88eb9、5d8a92e3、cd8757d7、b4ca2ae6、3640a0b0 | 完整场和短程取消通过，不能出发的请求保持停车，Teleop 正常。r13 禁行起点另有 bbbcec42 因定位先失效，未到预定断言。样本间隔 112.771 ms、年龄 100.601 ms。保留此前通过的 cfe4e957 与本轮 cd8757d7 |
| 转向、正向响应与独立调车 | 0e81f20a、7790c6fc、474b76c6、b7c15b2a | 正向实测 1.9941 m，稳速 1.32 s。转向响应及两项 SysId 取消通过。反向另列 |
| 光学、偏置视觉与跨坡 | a7a7a73c、a3ad9193、db7ba9d3、52bf3fdf | `arena-optics blind`、`arena-vision offset`、`arena-ramp over / around` 通过。其余组合未在 r14 重跑 |
| 跨停用的供电与视觉 | 203a2063 | `arena-power-cycle` 通过，切换前曝光、切换后到达的观测跨过切换点，车身位移 0.0000 m |

本轮检查 48 份日志和两份 main 对照的物理、供电有效性与队列计数。运行有效窗口内未见丢时、溢出或队列丢样计数增长。启动前的异常已在倒车表单列。前期调试里，菜单测试夹具尚未就绪及一次并发编译打断的场景没有形成可用验证，已按独占运行复查。各批次各自记录，未合并为通过率。

## r14 同版回放

![原记录与重算的重启过门数及执行结果在相同时间转换](assets/replay.png)

图 7　a2099e8e · +3.2 至 28.95 s。原记录和重算均在取消后重新计门。+23.04 s 两边都是 10 门，第二趟转入 `SUCCESS` 的时刻一致。取证使用 AdvantageScope 27.0.0-beta-2。逐字段比较覆盖图外的时间段和故障运行。

| 输入 → 当前代码 | 源日志 | 逐时刻配对 | 融合位姿记录 | 调度事件 | 原始表示不同 |
| --- | ---: | ---: | ---: | ---: | --- |
| r14 开发与最终批次 | 48 | 161,758 | 26,778 | 1,008 | 38 条，最大绝对差为轮力 7.11×10⁻¹⁴ N |
| r13 底盘改造前 | 12 | 53,942 | 8,580 | 326 | 3 条轮组目标，最大绝对差 6.94×10⁻¹⁸ |
| r10 成功倒车 | 1 | 2,341 | 364 | 14 | 0 |

按日志的记录时间逐项比较，字段未在该场景产生时不虚填。共选择以下 24 个键，r13 与 r10 实际出现 23 和 15 个。r14 没有仅在单侧出现的时刻。轮组目标数值最大差 4.44×10⁻¹⁶，可执行速度最大差 5.56×10⁻¹⁷，X / Y 轮力分别为 7.11×10⁻¹⁴ / 2.78×10⁻¹⁷ N。按 1e−9 复查均在范围内。其余选定键完全一致，含 `FAULT`、`FEEDBACK_FAULT` 和 `Idle`。这只说明相同输入下的重算结果，无法验证运行时采样是否稳定。

- `RobotState/Pose` 的融合位姿、纯里程计、精定位、健康、质量。`Drive` 的接纳视觉数、拒收样本数、请求类型、请求速度、可执行速度、模块目标及 X/Y 轮力。
- `Pathfinding` 的阶段、结果、已过门数、请求号和两个实际增益。`Auto` 的名称、门号和结果，另有 `Response/Result` 与 `Scheduler/Events`。
- 用 `scripts/wpilog_query.py replay-compare` 查全表。单列控制台、实际耗时和调度 JSON 的对象键序差异。重新核对原始数组时只按 JSON 对象内容比较，保留事件顺序。未要求与已删除的固定菜单或试调协议跨版兼容。

## r14 构建与复现

```sh
./gradlew --offline --max-workers=2 --console=plain build spotlessCheck \
  :test --rerun :simulation:test --rerun :simChecks --rerun \
  -PtestTier=withSpecial :simtestClasses :stageDeploy :simulation:buildPhysics --continue
```

- 本机重新执行的 JUnit XML 共 378 项，无失败、错误或跳过。`jdeps` 未发现 `pathplanning` 引用项目内库外模块。检查本地 jar 的两项原生 Auto 和裁剪结果。完整练习场保留一套 Choreo 关键点和网格，短程与三个赛季场地只需各自的网格。`stageDeploy` 仅在本机准备文件。
- 分别传入 `-PdriveOutput=TorqueCurrentFOC` 和 `-PsteerOutput=TorqueCurrentFOC`，两次均在启动前明确拒绝。没有把不支持的输出默默切回电压。
- 复现其余场景见[测试矩阵](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/test-plan.md#获批后的运行顺序)和[重启复查步骤](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/tasks.md#怎样复现对照)。源日志保留在本机，报告使用试次 ID 前八位定位。运行结束后才启动回放。

在项目根目录运行。日志查询使用[环境准备](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/docs/guidance/workspace-setup.md)中的 `AGENT_VENV`，依赖以项目当前环境为准。

```sh
./gradlew --max-workers=1 simAcceptance -Pscenario=pathfind-three-post \
  -PsimWorld=practice -Dfrc.sim.pose=1.20,4.00,0 -Dfrc.sim.vision.streams=false
# SOURCE 取本次输出的 source.wpilog 绝对路径。结束 SIM 后再启动 REPLAY。
unset HALSIM_EXTENSIONS
AKIT_LOG_PATH="$SOURCE" ./gradlew run
# REPLAY 取刚生成的回放文件。含空格的路径需加引号。
"$AGENT_VENV/bin/python" -I scripts/wpilog_query.py replay-compare "$REPLAY" --out "$REPLAY.csv"
```

## r14 评审结论与缺口

| 维度 | 结论与依据 |
| --- | --- |
| 需求完整性 | FR-1–3、7 看[方法索引](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/plan.md#方法索引)和四层依赖。FR-4–6 看菜单、退出与回放。FR-8–9 看三桩和独立调车。FR-10–11 看底盘与同输入对照 |
| 范围控制 | 按 r11–r14 的复审决定续改同一 PR。定位没有换算法，未改物理模型、设备依赖或上层状态图，未新建赛季任务。未发现需要另行偏离批准方案的改动 |
| 设计合理性 | 一个运行循环、一次过门通知、一份曝光历史、一种发布快照。较长文件仍保留需要共同阅读的设备采样与控制，具体长度见[文件表](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/specs/20261227-code-readability/plan.md#文件预算和命名) |
| 行为正确性 | 两项 Auto 和 Back 有完整证据。两次常规倒车、一次重启中断仍须保留为风险，带诊断的成功不能代替常规结果 |
| 边界与回归 | 取消、断连、设备故障、定位、非零原点、坏参数及超时沿用原保护。主线程周期和原生采样分别观察。未证实间断根因，未测试实车 |
| 一致性 | [驾驶站操作](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/docs/reference/verification-scenarios.md#动态寻路)、[在线调参](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/docs/guidance/tuning.md)、[底盘说明](https://github.com/yuhao1118/frc-2027/blob/7b165778fbbe3a70c3dcbf45589b24614191375b/src/main/java/frc/robot/subsystems/drive/AGENTS.md)已同步。练习从 Auto 查，独立标定仍从 Utility 查，旧协议查历史版本 |
| 交付可信度 | 当前与历史截图、失败与诊断、仿真与回放分列。等待用户复审，保持草稿，不合入 main |

</details>
