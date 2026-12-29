# 用 Navigator 创建和执行导航命令

**2026-12-29 · Yuhao 已批准，已实施。** [Navigator](../../src/main/java/frc/robot/pathplanning/Navigator.java) 每车一个，绑定一次底盘、定位、场地、规划器和时钟。调用方选动作和目标，按需配置本趟条件，再交给 Commands v3 调度。两种寻路共用一段协程，直接对位按住保持。

## 创建和调度命令

[RobotContainer.create](../../src/main/java/frc/robot/RobotContainer.java) 选择本车地图和模型，构造唯一的入口。Navigator 和三个具体命令各只有一个构造器。容器关闭时也通过 `navigator.stop()` 取消规划并停车。

```java
var planner = RoutePlanner.create(grid, config, mode == Mode.REPLAY);
var navigator = new Navigator(drive, poseState, layout.field(), planner, Timer::getTimestamp);
```

三个工厂分别返回同名的具体命令。单点传场地位姿，门序传带方向、约束和自转要求的编辑点。

| 入口 | 返回值 |
| --- | --- |
| `directDriveToPose(Pose2d goal)` | [DirectDriveToPose](../../src/main/java/frc/robot/pathplanning/commands/DirectDriveToPose.java) |
| `pathfindToPose(Pose2d goal)` | [PathfindToPose](../../src/main/java/frc/robot/pathplanning/commands/PathfindToPose.java) |
| `pathfindThroughPoses(List<Point> points)` | [PathfindThroughPoses](../../src/main/java/frc/robot/pathplanning/commands/PathfindThroughPoses.java) |

[手柄绑定](../../src/main/java/frc/robot/controls/ControlBindings.java) 在已知净空、联盟已确定时按住对位。任务外层负责冻结换边目标和灯效。Back 仅在地图可用时安装。

```java
var nav = robot.navigator();
var pose = nav.directDriveToPose(target)
    .withApproachMeters(layout.approachMeters())
    .withManualOverride(controls::manualOverride);
var task = lights.alignAssistTask("assist-pose", pose::atGoal);
coroutine.await(WithLights.decorate(pose, lights, task));

// Back 单独绑定，松开即取消。
var path = nav.pathfindToPose(FieldConstants.GOAL)
    .logAs(PracticeNavigateToGoalOpMode.NAME, TELEOP)
    .onlyWhile(blueAlliance)
    .withManualOverride(controls::manualOverride);
new Trigger(() -> controls.assist() == Assist.PATHFIND).whileTrue(path);
```

[单点 Auto](../../src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java) 与[三桩 Auto](../../src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 各自创建一条命令。两者的 `canRunPractice` 都要求蓝方且未连接 FMS。地图上的桩位和门向只由三桩任务解释。

```java
// 单点 Auto 构造器
command = container.navigator().pathfindToPose(FieldConstants.GOAL)
    .logAs(NAME, AUTONOMOUS)
    .onlyWhile(this::canRunPractice);

// 三桩 Auto 构造器
var grid = container.navigationGrid();
var gates = ChoreoWaypoints.load(NAME);
var waypoints = withTangents(gates, grid);
command = container.navigator().pathfindThroughPoses(waypoints)
    .logAs(NAME, AUTONOMOUS)
    .onlyWhile(this::canRunPractice)
    .requireClearance(grid::clearsPosts);

// 各自的 OpMode 生命周期
@Override
public void disabledPeriodic() {
  command.log.recordPreview();
}

@Override
public void start() {
  super.start();
  Scheduler.getDefault().schedule(command);
}

@Override
public void close() {
  command.log.clearPreview();
}
```

- 每次工厂调用返回独立命令，所需资源与实际发速的 Drive 是同一对象。门序复制一次。首次执行后配置固定，重复调度重置结果、起点和计时。Java 子包间协作所需的构造器与执行方法公开，业务代码走三个工厂。
- `logAs` 只设置任务身份，省略时任务名为命令类名，来源为空。显式来源沿用 `AUTONOMOUS` 或 `TELEOP`，调度器仍记录类名。直接对位沿用 `Assist/*`。预览不搜索、不读增益、不写 Ready。`onlyWhile` 可选，急停、精定位及适用的通行检查始终生效。
- 过门动作可用 `onGatePassed` 在当拍提交请求。要停车等机构，父协程确认本趟实际运行、`cycle.await(first).successful()` 与 `first.succeeded()`，再等本次根图请求 `action.ready()`。失败、超时或替换即退出，只撤自己的未完成请求。两个练习 Auto 均不驱动电梯。

## 每拍谁作决定

1. **调度前**，Drive 发布 PoseState，Navigator 读取 `planner.pollInputs()`，交给 `Logger.processInputs("Pathfinding/Inputs", inputs)`。REAL/SIM 有效地图共用一个原生 LocalADStar 线程，只搜索空间点。主线程每 10 ms 取候选与错误，空拍不沿用上一拍的点。REPLAY 恢复同一缓冲、地图、编辑点和启动增益，不建搜索线程。
2. **启动时**，命令记录任务并清旧轨迹，Navigator 读增益，检查驾驶员接管、任务许可、定位、静止与整条门序通行条件。被拒绝时记录 Ready=false 和 FAULT，不提交搜索。从首次提交前开始计时，等路限 1 s，全程限 14 s。
3. **等路时**，停车让拍。每次恢复先核接管、许可、实测移动和时限，再推进一次规划。GridSearch 核同格、5 cm 起点漂移、1 mm 终点误差及真实末锚。单点平滑遇阻时复核原折线，门序每拍最多接一段，保留门向、额外净空、首边复核和分段约束。
4. **空间路线完整后**，两者共用原生建轨与时间戳检查。单点保留削峰，时间轨迹非法时仍在原 1 s 内等下一份候选。门序接齐后无整条替代候选，建轨失败即退出。每份完整候选只定时一次，每趟最多交付一条轨迹，途中不换轨。
5. **最后有效候选在 k 拍到达**，单点 k 拍首次发速。门序 k+1 拍建轨，并预留末门持稳时间，单门也检查。普通门序当拍发速。多圈先检查组合轮速，再保持 Idle 一拍，k+2 复查后发速。
6. **跟随时**，用同一个 `Step` 记录参考、检查跟偏、净空和过门方向，再通知过门，或把场地速度转成 `robotVelocity` 交给 Drive。末门连续持稳 100 ms 才成功，中途漂出恢复纠偏。直接对位保留独立循环、5 s 首次到位时限和 150 ms 持稳判定，随后继续纠偏。三者共用 PoseController，最终离散化和轮力归 Drive。
7. **退出时**，两种寻路的 `onExit` 当拍停车并清理未拼完的路线、待取端点及提交错误。途中接管记 MANUAL_OVERRIDE，许可丢失记 FAULT，调度取消记 CANCELLED。取消不等协程恢复。原生搜索无请求编号，相同端点的旧结果仍要按本次几何重验。

## 目录与取舍

相对 [PR32 基线](https://github.com/yuhao1118/frc-2027/commit/53e3f6e4f6922204c55b2d499c0f220d934344aa)，从 `src/main/java/frc/robot/` 起算。单个数字表示行数未变。迁移行数只计一次。

```text
pathplanning/
├── + Navigator.java                       226  绑定依赖，创建命令，组织等路、交轨、跟随与停车
├── commands/                                   从 commands/drive/ 迁入
│   ├── → DirectDriveToPose.java     173 → 187  接近、保持与实时到位
│   ├── → PathfindToPose.java        150 →  89  单目标、接管、许可与结果
│   └── → PathfindThroughPoses.java  172 → 103  门序、净空、通知与结果
├── input/
│   ├── ChoreoWaypoints.java               198  编辑点解析和回放
│   ├── NavigationGrid.java                 36  通行查询
│   └── TrajectoryConfig.java               80  约束、预算、容差
├── planner/
│   ├── ~ RoutePlanner.java          220 → 221  空间路线、定时和候选取舍
│   ├── ~ GridSearch.java            239 → 239  原生搜索与输入缓冲
│   ├── GatePathBuilder.java               236  逐门拼接、约束和下标
│   ├── ~ TrajectoryGenerator.java   243 → 242  共用定时和校验
│   └── TrajectorySegment.java             165  整轨、门和多圈采样
├── execution/
│   ├── ~ MotionChecks.java          139 → 161  时限、净空、方向与共用持稳判定
│   └── ~ ExecutionLog.java           92 → 117  任务身份、预览和运行记录
└── follower/
    ├── ~ GatedTrajectoryFollower.java 161 → 153  推进相位、判门和到位
    └── PoseController.java                159  反馈、限幅和调参
commands/drive/                                 三个导航命令迁出，余下七个文件
├── ~ AssistDriveAlongLine.java      127 → 128  沿线辅助
├── CharacterizeDrive.java                138  底盘辨识
├── ~ DriveCommands.java             111 →  47  输入整形、坐标转换和沿线接管
├── ~ DriveResponse.java             245 → 246  响应测量
├── DriveWithHeading.java                   75  保向
├── TeleopDrive.java                        64  默认驾驶
└── WheelRadiusCalibration.java            138  轮径标定
```

三个命令 **495 → 379 行**。删除 `DriveCommands.awaitTrajectory` 和两份寻路循环，预热归 Navigator。两个目录合计 22 → 23 个 Java 文件，3,361 → 3,448 行。加上容器、手柄和两个 Auto 的接线，生产 Java **净增 78 行**。保留独立的直接对位循环和三条命令的资源、取消、配置语义。共用代码集中在调度顺序和运动检查，未增加 Builder、请求类或命令基类。

## 与原生库的边界

- [PathPlannerLib 2027.0.0-alpha-4.1](../../vendordeps/PathplannerLib.json) 的 11 份相关源码与[上游 7fbd798](https://github.com/mjansen4857/pathplanner/tree/7fbd7980c5f81874d56a5b64c39fb8d8c3037352/pathplannerlib/src/main/java/com/pathplanner/lib) 一致。沿用 `AutoBuilder` 与 [ChoreoLib 2027.0.0-alpha-3](../../vendordeps/ChoreoLib.json) `AutoFactory` 的一次绑定、按目标创建命令。两个工厂均使用 Commands v2，本项目使用 [v3](../../vendordeps/CommandsV3.json)。
- 原生 [PathfindingCommand](https://github.com/mjansen4857/pathplanner/blob/7fbd7980c5f81874d56a5b64c39fb8d8c3037352/pathplannerlib/src/main/java/com/pathplanner/lib/commands/PathfindingCommand.java#L251-L390) 在小于 0.5 m 时可直接结束，途中可换轨。[FollowPathCommand](https://github.com/mjansen4857/pathplanner/blob/7fbd7980c5f81874d56a5b64c39fb8d8c3037352/pathplannerlib/src/main/java/com/pathplanner/lib/commands/FollowPathCommand.java#L97-L185) 用时间推进事件与结束。这里直接复用原生 Pathfinder、路径、定时、采样与 10 ms 的 PPHolonomicDriveController，保留本车的候选回放、实测过门、持稳与退出规则。
- [v3 调度器异常路径](https://github.com/wpilibsuite/allwpilib/blob/4817543253e343afcf2b630537e995d74d21db62/commandsv3/src/main/java/org/wpilib/command3/Scheduler.java#L1090-L1129)不保证出错命令的退出钩子执行。回调抛异常仍有未停车风险，正常取消测试不覆盖该情况。

## 验收

macOS 27.3 arm64，Temurin 25.0.4.1，MuJoCo 3.11.0，Combat A。仿真使用标准驾驶站场景、种子 6766、标称电池和轮胎，关闭视频流。未进行实车、真手柄、Linux 或 Windows 验证。

**构建与测试。** `./gradlew build :simChecks -PtestTier=withSpecial --continue` 通过。机器人 311 项、物理库 52 项、驾驶站输入 8 项，合计 371 项，无跳过。覆盖命令隔离和 Drive 归属、首拍与超时、单点坏定时后重试、同拍取消、单门无监听的预算、多圈首速前复查、重调度和过门请求。发现可经公开的 `log.setTask` 修改已启动命令的身份，新增断言复现后，在 [ExecutionLog](../../src/main/java/frc/robot/pathplanning/execution/ExecutionLog.java) 锁定首次请求后的身份，[回归测试](../../src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java) 通过。直接对位由 [DriveAssistTest](../../src/test/java/frc/robot/commands/drive/DriveAssistTest.java) 验证，整车 `teleop` 对齐项只覆盖沿线辅助。

**整车。** 完成 24 个[场景组合](../../docs/reference/verification-scenarios.md#动态寻路)。锁定日志身份、整理实参后，再用最终版定向复测 7 次。合计 31 次通过，另保留 1 次物理丢时失败。统计按运行次数，含重复场景。

| 场地 | 单点 Auto / Back | 三桩 | 菜单 |
| --- | --- | --- | --- |
| 练习场 | 4.504 / 4.485 s 到达 Goal (15.2, 4, 0°) | 一条轨迹，16 门，真值自转 6.0023 圈 | 通过 |
| 2024 | 5.304 / 5.288 s 到达 | 门 1、4、5、9、12、13 禁行，拒动 | 通过 |
| 2025 | 5.312 / 4.980 s 到达 | 门 4、5、12、13 禁行，拒动 | 通过 |
| 2026 | 终点禁行，两个入口均未搜索且停车 | 门 4、5、12、13 禁行，拒动 | 通过 |

- 练习场另测 Teleop、重启、两组起点偏摆、取消、红方与未知联盟、禁行起点和盲区恢复。最终版复测菜单、Back、取消、重启、默认增益三桩和两次在线调参。首趟调参客户端未收到主题，记录仍是 5 / 5，计入默认值复测。订阅主题后仅向本机 SIM 写入，三桩采用 5.5 / 4.5，单点采用 5.5 / 5。启动输入、首次纠偏和回放一致，默认配置未改。
- 首次 `pathfind-cancel` 在 1169574.687908 s 跟随时，`Simulation/Physics/DroppedSeconds` 从 0 变为 1 ms，后累计 4 ms。[物理时钟](../../simulation/core/src/main/java/org/frcsim/physics/StepClock.java) 超出单次回调 20 个 1 ms 子步的预算，[整车检查](../../src/simtest/java/frc/robot/drive/ArenaChecks.java) 拒绝该样本。具体延迟来源未确定。原摆位 (5, 4, 0°) 两次复测均无丢时，松键、推杆、重按、锁轮、断连、禁用和模式切换均通过。没有修改仿真或判据。
- 对通过样本，[PathfindChecks](../../src/simtest/java/frc/robot/course/PathfindChecks.java) 输出的 32 个寻路区间首次发速为 8.596–291.860 ms，均小于 1 s。整车周期超过 10 ms 的有 19 / 13,207 拍，最长 32.399 ms，包含整车所有工作。16 次终点持稳均达到 100 ms，停车后最大真值位置误差 15.2 mm、角度误差 1.23°，最大估计位置误差 15.8 mm。

### 第八门后取消，再从第一门出发

下面两图均取自最终版 `restart-0afe606d` 的 AdvantageScope 原始日志。第二趟 1170106.673877 s 启动，229.246 ms 后一次性交付 127 个轨迹采样点，239.616 ms 时首次发速。图中青线为计划轨迹，车体来自真值，选中第二次通过第 8 门的 1170112.693049 s。全程最小真值净距 110.8 mm。

![三桩重启后通过第八门的仿真车体与整条计划路线](assets/route.png)

蓝线为门号，绿线为参考时间。首趟 1170101.924261 s 取消并停车。手动归位后，第二趟按 1–16 重新过门，真值自转 6.0004 圈。1170119.543558–1170119.644015 s 连续持稳后，结果为 SUCCESS，底盘回到 Idle。第二趟用时 12.970 s，低于 14 s 上限。停车后最大真值误差 9.0 mm / 0.750°。

![重启前后过门计数、轨迹进度、底盘请求与退出结果](assets/restart.png)

### 同版 REPLAY

31 份通过日志各自用生成时的程序重算。首轮沿用编译产物，最终版按常规 `run` 重算。核对场地、布局、地图、候选和增益，按时间戳比较原始输入与变化记录，逐个解析 `Scheduler/Events` 的 JSON 并保留同拍顺序。

| 样本 | 共同时间戳 | 导航、辅助、底盘请求和速度记录 | 轮组目标和轮力记录 | 调度事件 |
| --- | ---: | ---: | ---: | ---: |
| 四图及边界 24 次 | 17,686 | 40,091 | 25,486 | 548 |
| 最终版定向 7 次 | 9,083 | 27,480 | 16,767 | 214 |

- 675 条相关输入变化一致，其中候选与错误 276 条、反馈 50 条。导航与辅助、请求速度、事件内容与顺序一致。可执行速度最大差 1.67 × 10⁻¹⁶ m/s，目标轮速 2.78 × 10⁻¹⁶ m/s，轮角 4.44 × 10⁻¹⁶ rad，轮力 1.99 × 10⁻¹³ N，均低于[项目比较容差](../../scripts/wpilog_query.py) 10⁻⁹。
- 每份回放少源日志末拍，相关输入、控制和调度事件在尾拍均无变化。每份有 219 个仅源端存在的键，包括 208 个 Simulation、8 个 AlertGroups、2 个 Logger 和本机 `Pathfinding/MapFile`。控制台文字不同，26 份的调度事件字符串格式不同，解析后 762 个事件均一致。丢时失败样本也单独回放，未计入通过数。
- 复现用 `./gradlew simAcceptance -Pscenario=restart -Pworld=practice -Dfrc.sim.vision.streams=false`，将本次 `source.wpilog` 绝对路径设为 `AKIT_LOG_PATH` 后执行 `./gradlew run`，再用 `scripts/wpilog_query.py replay-compare` 检查 `source_replayed.wpilog`。本地日志与输出保留在 `.trae/acceptance/` 和 `.trae/r4/`，未纳入版本管理。验收进程、NT 客户端和本次 AdvantageScope 会话均已关闭。
