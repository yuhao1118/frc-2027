# Navigator 的四个导航命令与场地地图

**2026-12-29 · Full · r6 已由 Yuhao 确认「可以，按 r6 实施，开干」，本地实施和桌面验收完成。** Yuhao 已批准的三个命令和寻路调度已在 [PR #34](https://github.com/yuhao1118/frc-2027/pull/34) 实施，基线为 `0c2b674`。本次增加沿线驾驶，由命令流式绑定驾驶输入，同时整理场地与任务的归属，涉及构建和回放。文末另列已验收基线。

## 从调用处看四个动作

[Navigator](../../src/main/java/frc/robot/pathplanning/Navigator.java) 每车一个。[RobotContainer](../../src/main/java/frc/robot/RobotContainer.java) 绑定一次 Drive、PoseState、原生 Field、RoutePlanner 和时钟。入口和每个命令各一个构造器。四个工厂都只接收目标或门序，返回独立命令。本趟输入和条件在命令上配置。容器关闭时由 `navigator.stop()` 取消规划并停车。

| 工厂 | 返回命令 | 何时用 |
| --- | --- | --- |
| `directDriveToPose(Pose2d goal)` | `DirectDriveToPose` | 已知净空，车自动接近目标并停稳保持 |
| `directDriveAlongLine(Pose2d target)` | `DirectDriveAlongLine` | 已知净空，驾驶员进退，车只修正侧偏和朝向 |
| `pathfindToPose(Pose2d goal)` | `PathfindToPose` | 绕障到单点，停稳结束 |
| `pathfindThroughPoses(List<Point> points)` | `PathfindThroughPoses` | 按门序绕障，最终停车 |

### 按下两个面键时

[ControlBindings](../../src/main/java/frc/robot/controls/ControlBindings.java) 仅在本次装配或回放恢复的 `robot.field().getName()` 为 `practice-v3` 时安装两个绑定。沿用 `alignmentCommand`，每次按下冻结一次联盟目标。未知联盟停车并 `park()` 到松开。下例是已知联盟分支，两个动作都由同一条外层协程等待。

```java
var nav = robot.navigator();
boolean red = known.get() == Alliance.RED;
var target = FieldTransforms.forAlliance(FieldConstants.ALIGNMENT_POSE, red);
Command command;
Task task;

if (mode == Assist.LATERAL) {
  command = nav.directDriveAlongLine(target)
      .withDriverInput(controls::driveRequest);
  task = lights.headingAssistTask("assist-lateral");
} else {
  var pose = nav.directDriveToPose(target)
      .withApproachMeters(FieldConstants.APPROACH_METERS)
      .withManualOverride(controls::manualOverride);
  command = pose;
  task = lights.alignAssistTask("assist-pose", pose::atGoal);
}

coroutine.await(WithLights.decorate(command, lights, task));
controls.suppressAssist();
```

`DirectDriveAlongLine.withDriverInput(Supplier<DriveRequest> input)` 返回命令自身。沿线驾驶需要驾驶员持续控制进退，`withManualOverride` 则只判断是否退出。沿线命令每拍读取一次已记录的输入，同时算进退速度和判断横推、转向接管。Navigator 无需依赖 `DriveRequest`。

输入源必填，配置时拒绝 `null`。漏配时命令启动即记录 `Assist/Result=FAULT`，退出停车，不发速度请求。与直接对位一样，首次运行后锁定配置。再次调度沿用同一输入源，重新读取当拍输入。

两者共用 [FieldConstants](../../src/main/java/frc/robot/field/FieldConstants.java) 的蓝方目标 (3, 3, 0°)，点对位接近距 0.60 m。年度场地不安装这两个面键，也不让它们干扰其他辅助。训练场的导航格图失效时仍可直接对位。联盟、按键优先级、松开后才可重启和灯效都留在 controls。

### 两个独立 Command 组合相同的控制步骤

以 [DirectDriveToPose](../../src/main/java/frc/robot/pathplanning/commands/DirectDriveToPose.java) 的分工为准。两者直接实现 Commands v3 的 `Command`。Navigator 建命令，命令持有自己的保持循环，每次调度从本拍实测速度重新起步。两者都独占绑定的同一个 Drive，首拍即可发速，无需等路、建轨或调用寻路的取消逻辑。

| 顺序 | DirectDriveToPose | DirectDriveAlongLine |
| --- | --- | --- |
| 确定参考 | 目标局部 +X 是接近方向。以练习设置为例，起点局部 x < −0.60 m 时先跟接近点，误差 ≤ 0.10 m 且角差 ≤ 5° 后切终点一次 | 同一局部 +X 定义整条直线。纵向位置自由，无须驶到接近点或原点 |
| 检查输入 | 检查场内、启动增益、急停和精定位，接管看原始平移合量和转向 | 每拍只取一次 `DriveRequest`，含超时拍。先查连接和精定位，接管看原始横向投影和转向。沿轴推杆不退出 |
| 判断持稳 | 终点平面距离、合速、角差和角速度。接近段不累计持稳 | 只取横向距离和横向速度，加角差和角速度。允许沿线移动 |
| 更新时限 | 首次到位限 5 s，从接近点切到终点不重计。到位后被推离继续纠偏 | 首次到线限 5 s，稳定后首次丢线才重新开一轮 5 s |
| 计算输出 | `PoseController.calculate` 跟静止参考。场地系限幅，沿用启动时读取的在线增益和非有限输出保护 | `PoseController.alongLine` 在目标轴系先留纵向速度，再给侧向纠偏分配余量。沿用固定增益和慢速档 |
| 发速和退出 | 先判超时，再算 `robotVelocity` 并交给 Drive，记 `AtGoal`，到位后继续保持 | 同序发速，记 `OnLine`，保持 `AtGoal=false`，不能作为机构动作许可 |

共用 [TrajectoryConfig.alignmentLimits](../../src/main/java/frc/robot/pathplanning/input/TrajectoryConfig.java) 和 [MotionChecks.withinTolerance](../../src/main/java/frc/robot/pathplanning/execution/MotionChecks.java)。新增内嵌的 `MotionChecks.Alignment`，每次 `run` 建一个，只负责本轮连续 150 ms 持稳和首次稳定前的 5 s 时限。用现有 `stableSince`，先更新再判断超时，同拍达标优先。保持期间继续更新当前是否稳定。点对位首次持稳后解除时限。沿线只有从稳定到失线的那一拍才开始新一轮。

两个命令各自在启动时创建 `var alignment = new Alignment(clock.getAsDouble())`。点对位每拍执行 `atGoal = alignment.update(now, !approaching && within)`。沿线命令对应的几行如下。

```java
if (onLine && !within) {
  alignment = new Alignment(now);
}

onLine = alignment.update(now, within);
```

两边随后都检查 `alignment.timedOut(now)`，超时记 `TIMEOUT` 并退出，不能多发一拍速度。每次有效输出后让出一拍。两者各用 `onExit` 当拍停车并清自己的状态，`onCancel` 记 `CANCELLED`。保留现有故障、接管、取消顺序及 `Assist/*`、`Driver/LateralAlign`。沿线调度名从 `DriveLateralAlign` 统一为 `DirectDriveAlongLine`。沿线沿用原有的急停处理路径，未增加独立的急停判断、场内检查或在线增益读取。

只迁文件会留下两套持稳与计时逻辑。强行共用一个循环则要在读手柄、选参考、判断接管、控制坐标系和状态输出处逐项分支。两个命令沿用同样的步骤，共用持稳、限幅和手柄绑定流程，不增加基类、模式开关、Builder 或生命周期回调。

## 场地数据和策略分开维护

```text
src/main/
├── navigation/                           → fieldmap/
│   ├── field.properties                  − 默认 world 归 build.gradle
│   └── {practice,2024,2025,2026}/layout.properties  − 共四份
├── fieldmap/                             11 个源文件收为 6 个
│   ├── PathPlanner-License.txt           → 原许可
│   ├── practice/
│   │   ├── practice-v3.json              ~ WPILib Field 格式，14 个标签和 16.518 × 8.043 m
│   │   └── navgrid.json                  → PathPlanner 原图，格距 0.20 m
│   └── {2024,2025,2026}/navgrid.json     → 三张历年原图，格距 0.30 m
└── deploy/choreo/                        = 三桩点序、朝向、自转与区间约束
```

| 现有来源 | 唯一维护处和使用方式 |
| --- | --- |
| `wpilib`、`resource`、`flip` | [FieldDefinition](../../src/main/java/frc/robot/field/FieldDefinition.java) 按已有 `world` 选择原生布局。2024 用 `FRC_2024_CRESCENDO`，2025、2026 分别用 `FRC_2025_REEFSCAPE_WELDED`、`FRC_2026_REBUILT_WELDED`，直接调 `Field.loadField`。训练场用 `Field.loadFromResource("/fieldmap/practice/practice-v3.json")`。Choreo 仍对 2024 镜像 X，其余三场绕中心旋转，关闭恢复旧变换 |
| 训练场标签和尺寸 | 保留 `practice-v3`、全部姿态和尺寸，沿用 WPILib 同一组字段、顺序和缩进，`program` 从 `FRC` 统一为 `frc`。无配套底图，省略可选的 `field-image`。历年布局由库提供，仓库不存副本 |
| `nodeMeters`、`open`、`blocked` | [FieldGrid](../../src/main/java/frc/robot/field/FieldGrid.java) 从原图取 `nodeSizeMeters`、`field_size`、`grid[y][x]`。保留范围、行列、布尔值、封闭围栏和 2 mm 尺寸容差。各场已知格距和通行、禁行点作为 `FieldDefinition` 的启动校验，拒绝两份图一起放错或改空岛中心的情况。校验点不参与规划 |
| `alignment`、`approachMeters`、现有 `GOAL` | `FieldConstants` 放蓝方对位目标、接近距和单点 Goal (15.2, 4, 0°)。前两项只供练习场面键。单点 Auto 和 Back 在四图共用 Goal |
| `posts`、`postRadius`、`bounds` | `FieldConstants` 放三根软桩 (2,5)、(4,5)、(6,5)，半径 0.12 m，练习区 x ∈ [0.25, 7.75]、y ∈ [3, 7] m。[三桩 OpMode](../../src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 按最近桩算切向，检查车身外接半径加 5 cm 的边界和桩净空。只有有效练习图追加这两项。软桩不写入通用禁行格，仿真实体仍独立核对 |

**打包。** [build.gradle](../../build.gradle) 以 `providers.gradleProperty('world').getOrElse('practice')` 选场。构建时生成既有的 `fields/field.properties` 单行选择，只存在于产物。未知场地或缺源图时构建失败。同步 `stageDeploy`、`stageTestFiles`、`processResources`、jar 过滤及源码备份。桌面可访问四图，实车的项目地图资源和备份只保留所选场地及有效选择，许可随部署。原生部署路径仍为 `pathplanner/navgrid.json`。部署图与包内原图逐字比对，坏图只关闭寻路，不能回退到空图。模拟相机和机器人仍各取独立的原生 Field。

**同版回放的变化。** [FieldAssembly](../../src/main/java/frc/robot/field/FieldAssembly.java) 保留 `Field/World`、`Field/LayoutId`。`Field/Definition` 从旧 properties 文本改为 `Field.getJson()` 原文。REPLAY 用 [CourseAssetTest](../../src/test/java/frc/robot/course/CourseAssetTest.java) 同款 `Jsonb.instance().type(Field.class).fromJson(json)` 重建，启动输入自行保留原文。换边前核对场地、版型及 JSON 身份，错版或旧格式明确报错。地图原文、读取错误和比对结果仍从 `Pathfinding/Map` 恢复，不读取本机选图、部署文件或 NT。

策略常量随同版程序重算，旧日志需用对应旧程序。原来可修改日志里桩半径来影响回放，迁移后这项能力取消。用原文恢复标签的测试和三桩独立净空测试分别验证两种职责。保留 [现有地图损坏测试](../../src/test/java/frc/robot/field/FieldGridTest.java) 的已知障碍格反例。

## 代码归属和行数

相对本次基线，涉及的生产 Java 从 16 个文件、2,301 行减至 15 个文件、2,252 行，净减 49 行。下列行数包含注释和空行，改名按同一个命令计。

```text
src/main/java/frc/robot/
├── field/
│   ├── ~ FieldConstants.java                12 → 22，存放对位、Goal 和三桩坐标
│   ├── ~ FieldDefinition.java               223 → 164，原生选图、换边、身份校验
│   ├── ~ FieldAssembly.java                 128 → 128，启动输入和地图比对
│   ├── ~ FieldGrid.java                     228 → 172，栅格几何和通行判断
│   └── = FieldGeometry.java、FieldTransforms.java    原生几何、换边、接近点
├── opmode/auto/PracticeThreePostOpMode.java ~ 85 → 117，练习图专有的切向和净空
├── ~ RobotContainer.java                    370 → 370，ControlBindings.install(this)
├── controls/
│   ├── ~ ControlBindings.java               146 → 140，两键共用换边、灯效、等待和退出抑制
│   ├── ~ DriverControls.java                182 → 223，DriveRequest 处理投影、速度整形和慢速比例
│   └── ~ DriverIOGamepad.java               39 → 39，修正死区说明
├── commands/drive/
│   ├── → AssistDriveAlongLine.java          128 行，迁入下方 commands 并改名
│   ├── − DriveCommands.java                 47 → 0，两个静态方法归原有 DriveRequest
│   ├── ~ TeleopDrive.java、DriveWithHeading.java     64 → 63、75 → 75，共用输入换算
│   └── = CharacterizeDrive.java、DriveResponse.java、WheelRadiusCalibration.java
└── pathplanning/
    ├── ~ Navigator.java                     226 → 232，增加沿线工厂，根目录唯一 Java 文件
    ├── commands/
    │   ├── → DirectDriveAlongLine.java      128 → 140，驾驶员进退，横向和车头纠偏
    │   ├── ~ DirectDriveToPose.java         187 → 182，接近、保持和实时到位
    │   └── = PathfindToPose.java、PathfindThroughPoses.java
    ├── = input/                             约束、编辑点、通行查询
    ├── = planner/                           拼路与一次定时
    ├── ~ execution/MotionChecks.java         161 → 185，内嵌 Alignment，寻路检查不变
    └── = follower/                          复用 PoseController 两种计算和原跟随器
```

`DriveRequest.lateralOverride(axis)` 用整形前的横向投影，`velocityIn(model, heading)` 在给定朝向下返回速度。默认驾驶和保向传车头，沿线传目标轴。慢速比例只定义一次。以后修改接管阈值找 `DriverControls`，调整到线稳态找 `MotionChecks`，修改接近距离找 `FieldConstants`。四个算法包不依赖驾驶绑定或练习任务。响应试验仍受 `isPracticeSegmentFree` 限制。

## 两种寻路仍用同一段协程

```java
// Back 按住期间由 Trigger 调度
var path = nav.pathfindToPose(FieldConstants.GOAL)
    .logAs(PracticeNavigateToGoalOpMode.NAME, TELEOP)
    .onlyWhile(blueAlliance)
    .withManualOverride(controls::manualOverride);
new Trigger(() -> controls.assist() == Assist.PATHFIND).whileTrue(path);

// 单点 Auto
command = container.navigator().pathfindToPose(FieldConstants.GOAL)
    .logAs(NAME, AUTONOMOUS)
    .onlyWhile(this::canRunPractice);

// 三桩 Auto
var gates = ChoreoWaypoints.load(NAME);
boolean practice = container.navigationGrid().matches(FieldAssembly.PRACTICE);

if (practice) {
  gates = withTangents(gates);
}

var route = container.navigator().pathfindThroughPoses(gates)
    .logAs(NAME, AUTONOMOUS)
    .onlyWhile(this::canRunPractice);

if (practice) {
  command = route.requireClearance(PracticeThreePostOpMode::clearsPosts);
} else {
  command = route;
}
```

[单点 Auto](../../src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java) 和三桩 Auto 始终可选，要求蓝方且未接 FMS。年度场地仍预览原始门序并做地图预检。Back 需要有效地图和蓝方。Auto 在 `disabledPeriodic` 预览，`start` 启动根图再调度命令，`close` 清预览。首次运行后配置固定，重复调度重置状态。门序复制一次。省略 `logAs` 时用命令名和空来源。预览不读增益、不搜索、不写 Ready。

过门动作可用 `onGatePassed` 在当拍提交请求。要停车等机构，父协程确认本趟实际运行、`cycle.await(first).successful()` 与 `first.succeeded()`，再等本次根图请求 `action.ready()`。失败、超时或替换即退出，只撤自己的未完成请求。两个练习 Auto 均不驱动电梯。

### 寻路每拍的数据流

1. **调度前**，Drive 发布 PoseState，Navigator 读取 `planner.pollInputs()`，交给 `Logger.processInputs("Pathfinding/Inputs", inputs)`。REAL/SIM 有效地图共用一个原生 LocalADStar 线程，只搜索空间点。主线程每 10 ms 取候选与错误，空拍不沿用上一拍的点。REPLAY 恢复同一缓冲、地图、编辑点和启动增益，不建搜索线程。
2. **启动时**，命令记录任务并清旧轨迹，Navigator 读增益，检查驾驶员接管、任务许可、定位、静止与整条门序通行条件。被拒绝时记录 Ready=false 和 FAULT，不提交搜索。从首次提交前开始计时，等路限 1 s，全程限 14 s。
3. **等路时**，停车让拍。每次恢复先核接管、许可、实测移动和时限，再推进一次规划。GridSearch 核同格、5 cm 起点漂移、1 mm 终点误差及真实末锚。单点平滑遇阻时复核原折线，门序每拍最多接一段，保留门向、额外净空、首边复核和分段约束。
4. **空间路线完整后**，两者共用原生建轨与时间戳检查。单点保留削峰，时间轨迹非法时仍在原 1 s 内等下一份候选。门序接齐后无整条替代候选，建轨失败即退出。每份完整候选只定时一次，每趟最多交付一条轨迹，途中不换轨。
5. **最后有效候选在 k 拍到达**，单点 k 拍首次发速。门序 k+1 拍建轨，并预留末门持稳时间，单门也检查。普通门序当拍发速。多圈先检查组合轮速，再保持 Idle 一拍，k+2 复查后发速。
6. **跟随时**，用同一个 `Step` 记录参考、检查跟偏、净空和过门方向，再通知过门，或把场地速度转成 `robotVelocity` 交给 Drive。末门连续持稳 100 ms 才成功，中途漂出恢复纠偏。最终离散化和轮力归 Drive。
7. **退出时**，两种寻路的 `onExit` 当拍停车并清理未拼完的路线、待取端点及提交错误。途中接管记 MANUAL_OVERRIDE，许可丢失记 FAULT，调度取消记 CANCELLED。取消不等协程恢复。原生搜索无请求编号，相同端点的旧结果仍要按本次几何重验。

## 与原生库的边界

- [PathPlannerLib 2027.0.0-alpha-4.1](../../vendordeps/PathplannerLib.json) 的 11 份相关源码与[上游 7fbd798](https://github.com/mjansen4857/pathplanner/tree/7fbd7980c5f81874d56a5b64c39fb8d8c3037352/pathplannerlib/src/main/java/com/pathplanner/lib) 一致。沿用 `AutoBuilder` 与 [ChoreoLib 2027.0.0-alpha-3](../../vendordeps/ChoreoLib.json) `AutoFactory` 的一次绑定、按目标创建命令。两个工厂均使用 Commands v2，本项目使用 [v3](../../vendordeps/CommandsV3.json)。
- 原生 [PathfindingCommand](https://github.com/mjansen4857/pathplanner/blob/7fbd7980c5f81874d56a5b64c39fb8d8c3037352/pathplannerlib/src/main/java/com/pathplanner/lib/commands/PathfindingCommand.java#L251-L390) 在小于 0.5 m 时可直接结束，途中可换轨。[FollowPathCommand](https://github.com/mjansen4857/pathplanner/blob/7fbd7980c5f81874d56a5b64c39fb8d8c3037352/pathplannerlib/src/main/java/com/pathplanner/lib/commands/FollowPathCommand.java#L97-L185) 用时间推进事件与结束。这里直接复用原生 Pathfinder、路径、定时、采样与 10 ms 的 PPHolonomicDriveController，保留本车的候选回放、实测过门、持稳与退出规则。
- [v3 调度器异常路径](https://github.com/wpilibsuite/allwpilib/blob/4817543253e343afcf2b630537e995d74d21db62/commandsv3/src/main/java/org/wpilib/command3/Scheduler.java#L1090-L1129)不保证出错命令的退出钩子执行。回调抛异常仍有未停车风险，正常取消测试不覆盖该情况。
- 核对 WPILib `fields-java 2027.0.0-alpha-8` 的 `org/wpilib/fields/{Fields,Field}.java` 和 `frc/*.json`。已逐场核对标签数量、格图尺寸、格距、行列、现有校验点和 Goal 所在格。原生 Field 提供标签和尺寸，`Field.fromJson` 私有。Choreo `ChoreoAllianceFlipUtil.Flipper` 提供镜像与旋转。PathPlanner [LocalADStar](https://github.com/mjansen4857/pathplanner/blob/7fbd7980c5f81874d56a5b64c39fb8d8c3037352/pathplannerlib/src/main/java/com/pathplanner/lib/pathfinding/LocalADStar.java#L94-L125) 读取部署格图，忽略读取异常，因此仍需独立校验。历年原图出自 [PathPlanner GUI 发布资源](../20261224-dynamic-pathfinding/research.md)，2024 和 2026 原图与 WPILib 尺寸相差 1 mm。
- 沿用[三队源码对照](../20261225-navigation-followup/research.md#三队如何处理)的驾驶分工依据。1678 `0f403dd` 的 `ControlBoard.configureBindings` 绑定驾驶，2910 `921c85b` 的 `SwerveSubsystem.getChassisSpeedsFromJoysticks` 处理联盟平移，254 `ae1aa58` 的 `DriveMaintainingHeadingCommand` 处理保向。这里复用已有驾驶意图和联盟视角，保向仍归手动驾驶，不增加姿态重置入口。

## 本次验收 · r6

**2026-12-29，macOS 桌面，WPILib Java 25。** 377 项测试通过，19 个整车组合均取得通过样本。2024 单点 Auto 首次因里程计采样中断退出，保留失败记录，原配置复测通过。20 份日志均已回放。未跑实车、真手柄、部署或线上 CI。

### 命令、场地与构建

- [x] **命令和仲裁**。[DriveAssistTest](../../src/test/java/frc/robot/commands/drive/DriveAssistTest.java) 和 [RobotContainerTest](../../src/test/java/frc/robot/RobotContainerTest.java) 覆盖漏配、锁定、重调度、单拍读取、蓝红与未知联盟、沿轴进退、慢速、接管和灯效释放。两种对位均先查 5 s 超时再发速，150 ms 持稳与超时同拍时持稳优先。到点漂出继续保持，到线后偏出才重计。训练场坏图仍可对位，年度场地两个面键不抢占保向和 Back。
- [x] **选图和回放输入**。[FieldStartupTest](../../src/test/java/frc/robot/field/FieldStartupTest.java) 核对四图每个标签的姿态、尺寸和换边。替换日志中 3 号标签的 x 坐标，回放使用 7.8 m，本机仍为 7.9 m。错版、旧格式、格图缺失、两副本同时放错和围栏破口均有拒绝用例。普通路线可穿过软桩，[三桩专用检查](../../src/test/java/frc/robot/opmode/auto/PracticeThreePostOpModeTest.java) 拒绝擦桩。子进程确认有效图只起一个搜索线程，坏图和回放不新建线程。
- [x] **测试和打包**。`./gradlew build :simChecks -PtestTier=withSpecial --continue` 通过，机器人 317 项、物理库 52 项、驾驶站输入 8 项（Gradle 判定已是最新），无跳过。电梯复位测试出现与基线相同的 Talon FX 13 桌面报错 `-10021`，该项通过。依次执行 `./gradlew jar stageDeploy -Pworld=…` 选择 2024、2025、2026，最后省略参数恢复练习场。逐份比对 jar 资源、有效选择、源码备份和部署目录，仅有选中的格图、对应布局资源及所需许可和轨迹。`2099` 和 `invalid` 均在构建时被拒绝。
- [x] **维护入口**。按根说明、架构表、模块规则、部署和坐标文档走读。改坐标找 [FieldConstants](../../src/main/java/frc/robot/field/FieldConstants.java)，换图找 [fieldmap](../../src/main/fieldmap/)，改门序找 [Choreo](../../src/main/deploy/choreo/practice-three-post.traj)。四张格图和许可与迁移前逐字节一致。训练场 JSON 仅统一排版和 `program` 大小写。现行说明中的旧路径、类名和链接已核对。

### 整车 SIM

- [x] 按[标准场景](../../docs/reference/verification-scenarios.md#动态寻路)串行执行 `./gradlew --max-workers=1 :simAcceptance -Pworld=… -Pscenario=… -Dfrc.sim.vision.streams=false --no-build-cache`。关闭画面流，保留相机成像和定位。四场各跑菜单、单点 Auto、Back、三桩。练习场另跑 `teleop`、`restart` 和 `pathfind-cancel`，取消使用 `-Dfrc.sim.pose=5,4,0`。

| 场地 | 单点 Auto / Back，预期 Goal (15.2, 4, 0°) | 三桩 | 菜单 |
| --- | --- | --- | --- |
| 练习场 | 4.500 / 4.488 s 到达 | 16 门，真值自转 6.0024 圈，最小真值净距 155.6 mm | 通过 |
| 2024 | Auto 首次退出，复测 5.786 s 到达。Back 5.276 s 到达 | 门 1、4、5、9、12、13 禁行 | 通过 |
| 2025 | 5.275 / 4.956 s 到达 | 门 4、5、12、13 禁行 | 通过 |
| 2026 | 两个入口均拒绝禁行 Goal | 门 4、5、12、13 禁行 | 通过 |

禁行任务均未搜索或发出导航速度。练习场三桩重启后重新过 16 门，真值自转 6.0007 圈。取消场景覆盖松键、推杆、重按、锁轮、断连、禁用和模式切换。通过样本的 16 个寻路区间首次发速为 9.542–302.914 ms，整车周期超过 10 ms 的有 11 / 6,306 拍，最长 31.459 ms。8 次终点持稳均超过 100 ms。停车后相对预期终点的最大真值误差为 14.7 mm / 0.872°，最大估计位置误差 14.6 mm。

**沿线接管。** AdvantageScope 打开 `teleop-3160a4a5`。蓝线为转向输入，绿线为实测角速度。1174798.730694 s 转向达到 −0.40，超过 0.15 阈值。当拍记录 `MANUAL_OVERRIDE`、`Idle`，下一拍恢复手动驾驶。按键保持期间没有重启。1174799.381289 s 重按，1174799.530642 s 断连，当拍取消并停车。此段验证接管与断连，持稳和直接对位由命令与容器测试覆盖。

![沿线驾驶中转向接管，松键重按后手柄断开，底盘请求回到 Idle](assets/line.png)

**2024 首次退出与复测。** `pathfind-auto-b81c18ec` 的相邻里程计采样在 1174862.960416 和 1174863.142049 s，相隔 181.6 ms。1174863.066525 s 样本年龄达 106.1 ms，超过 [DrivePoseEstimator](../../src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java) 的 100 ms 门槛。当拍定位变为 `UNAVAILABLE`，导航记 `FAULT`，底盘回到 `Idle`。地图校验正常，物理丢时为零。采样中断的根因尚未确定，未调整定位门槛、物理模型或通过判据。

同配置复测 `pathfind-auto-d3127487`。下图取自 AdvantageScope 的 2024 场地，蓝方在右，青线为计划轨迹，车体来自仿真真值。选中 1174956.562090 s，距 Stage 西支脚的真值净距最小，为 119.2 mm。1174961.491541–1174961.591911 s 持稳后结束，停车后最大真值误差 11.6 mm / 0.004°，最大估计位置误差 11.4 mm。

![2024 CRESCENDO 从右侧蓝方出发，真值车体绕过 Stage 西支脚](assets/crescendo.png)

### 跨场地 REPLAY

- [x] 每份源日志用同版 `AKIT_LOG_PATH=<绝对路径> ./gradlew run` 重算。练习场日志加 `-Pworld=2025`，年度日志用默认练习场。20 份均从日志恢复正确场地。原生 Field JSON 与训练场文件或 WPILib 对应资源逐字节一致，标签依次 14、16、22、32 个。格图原文与对应源图相同。
- [x] 用 [replay-compare](../../scripts/wpilog_query.py) 比较输出，再核对共同时间戳上的变化记录与调度事件顺序。19 份通过日志共有 13,313 个共同时间戳，1,097 条场地、驾驶、联盟和寻路输入记录一致，含候选与错误 136 条、反馈 28 条、编辑点 18 条。32,015 条导航、辅助和底盘请求及速度记录一致。19,684 条轮组目标和轮力记录中仅轮角有浮点差异，最大 4.44 × 10⁻¹⁶ rad，低于 10⁻⁹ 容差。14 份调度事件字符串有差异，按 JSON 解析并保留同拍顺序后，400 个事件全部一致。首次失败样本另计，301 个共同时间戳、14 个事件，重现定位失效及停车。
- **边界**。20 份的控制台文本均有差异。每份仅源端有 219 个字段，包括 208 个仿真、8 个告警、2 个 Logger 和本机地图路径。每次原生回放均少源日志末拍，其中 6 份通过样本与 1 份失败样本在该拍还有融合位姿变化，未计入对照。相关输入、导航、底盘请求、轮组和调度事件在末拍均无变化。原始日志与比较表留在本机 `.trae/acceptance/` 和 `.trae/r6/`。旧版 properties 日志仍需用对应版本的程序回放。

## 已验收基线 · 仅对应三个命令的版本

以下数据和图来自已实施的 `0c2b674`，不作为本次改动的通过证据。相对 [PR32](https://github.com/yuhao1118/frc-2027/commit/53e3f6e4f6922204c55b2d499c0f220d934344aa)，原三个命令 495 → 379 行。两个 Java 目录合计 22 → 23 个文件，3,361 → 3,448 行。含装配、绑定及 Auto，生产 Java 净增 78 行。删除 `DriveCommands.awaitTrajectory` 和两份寻路循环，预热归 Navigator。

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
