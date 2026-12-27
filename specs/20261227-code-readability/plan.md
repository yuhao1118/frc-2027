# Utility 选任务，Drive 命令执行一趟

Full r10 · [评审入口](spec.md) · [调研](research.md) · [实车与短程](examples/DriveResponse.md) · [在线试调](examples/TunableDouble.md) · [验证](test-plan.md) · [实施顺序](tasks.md)

## 按任务找入口

**要看选了什么，读 [PathfindingOpModes](examples/PathfindingOpModes.md#菜单和-back-分别怎么接入)。要看车怎么动，读 [PathfindToPose.run](spec.md#先读唯一的速度出口)。** 一趟里等不到路看 `planner`，过门速度看 `follower`，车为何被挡下看 `execution`。`input` 定义共用的数据。

```text
地图终点 → mapGoal       → 单点 Utility 或 Back ┐
三桩点列 → threePostGoal → 三桩 Utility         ┴→ PathfindToPose.run 持有 Drive
          首拍    实测起点 + RouteGoal → RoutePlanner.start / poll → TrajectorySegment
          每拍    段 + 实测 + 时间 + 启动时确定的反馈 → GatedTrajectoryFollower.step → Step
          命令    验参考 → 交付过门动作 → 本段结束则停，否则转车体系发速
          下一段  停车许可通过 → 以当拍实测、原目标、已放行门号重新规划
```

[完整执行例子](examples/PathfindToPose.md#把一趟车走完)顺着时间读。下表只看编译依赖。`execution` 是 `pathplanning` 的一个独立 Java 包，依赖指向下层，原三包不反向引用它。

| 打开哪里 | 可以依赖 | 到哪里停止 |
| --- | --- | --- |
| `pathplanning/input` | WPILib 几何、PathPlanner 配置，Choreo 文件边界另用 Gson 和 AdvantageKit | 不见任何 `frc.robot` 的其他包。文件只提供编辑点，不知道路线和读取时机 |
| `pathplanning/planner` | `input`、原生 `Pathfinder`、PathPlanner 和既有 AdvantageKit 候选及诊断记录 | 公开 `RoutePlanner` 与只读 `TrajectorySegment`。其余四个实现包内可见，不能发底盘请求 |
| `pathplanning/follower` | `planner.TrajectorySegment` 的只读门与样本、`input.TrajectoryConfig`、静态线段距离、数学类型 | 公开 `GatedTrajectoryFollower`，每拍只调 `step`。不读规划器、地图、菜单、NT 或日志，不创建线程 |
| `pathplanning/execution` | 只读 `input`、`TrajectorySegment` 和 `Step`，标准 Java 回调、WPILib 值和现有 AdvantageKit 记录 | 不引用 Drive、输入设备、PoseState、调度器、具体比赛和菜单。不推进跟随、选策略或发速 |
| `field` | `Grid` 实现栅格查询，场地文件给出边界、点和方向 | 只解释场地数据，不决定练习任务要避开哪根桩 |
| `opmode/utility/pathfinding` | `PathfindingOpModes` 选目标、调度命令。`ThreePost` 只在本入口读两个数，`ThreePostGoal` 只构建门序 | 目标不取实测起点。模式不接触跟随循环 |
| `commands/drive` | 命令读本车、启动反馈与当拍实测，调用库，独占 Drive | 不导入 OpMode、三桩或 NT。`Result` 和 `Reason` 在机器人侧 |
| `RobotContainer`、绑定 | 容器装配与释放资源。`PathfindingAssembly` 配依赖。Back 按原优先级直接绑定命令 | 预览不锁起点，图不可用不绑 Back。绑定不选择训练菜单 |

**为什么撤掉 `practice` 包。** 训练说明用途。分层要回答谁编排、谁能独立执行。[PracticeRoutes](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/auto/PracticeRoutes.java#L37) 的三桩规则不能单独调度，放在拥有这些规则的训练入口旁。可独立调度的能力是 `PathfindToPose`，从任何合法起点执行一次 `RouteGoal`。地图终点由装配直接生成，不需要 `field/PracticeGoals`。

**为什么保留 `utility/pathfinding`。** 一起阅读的只有[两项菜单](examples/PathfindingOpModes.md)与三桩目标。菜单管选择、启动、参数寿命，三桩几何只给这个任务用。没有单独的训练层、试调层或跨模式服务。轮径、响应和 SysId 沿用各自入口。以后只有正式比赛流程才恢复 `opmode/auto`。

## 文件预算和命名

两棵树列全命令、自动、Utility、场地和路径模块，也列出外围接线。省略 `.java`。`=` 原样，`~` 调整，`-` 删除，`+` 新增，`→` 或 `←` 为移动或改名。提案树按阅读顺序排。IDE 按字母排序时，先找与包名相应的 `*Planner / *Follower`。沿用 `pathplanning/AGENTS.md` 首屏标明这两个入口、唯一执行命令和执行判据，不加索引类。

```text
当前
src/main/java/frc/robot/
├─ Robot  RobotContainer  controls/ControlBindings  subsystems/power/PowerManager
├─ field/
│  └─ FieldAssembly  FieldConstants  FieldDefinition  FieldGeometry  FieldTransforms
├─ commands/drive/
│  ├─ AssistDriveAlongLine  CharacterizeDrive  DirectDriveToPose  DriveCommands
│  ├─ DriveResponse  DriveWithHeading  TeleopDrive  WheelRadiusCalibration
│  ├─ FollowTrajectory                    - 固定样本跟随和 Trial 一起退出
│  └─ PathfindToPose                      ~ 等路、跟随和续段
├─ opmode/
│  ├─ RobotOpMode  teleop/DriverTeleop    = 根图与手动
│  ├─ auto/
│  │  ├─ PracticeNavigateToGoalOpMode    → utility/pathfinding/PathfindingOpModes
│  │  ├─ PracticeThreePostOpMode         - 三桩并入上项
│  │  ├─ AutoFactory                      - 拆除固定登记、动态转发和预热混合入口
│  │  └─ PracticeRoutes                   → opmode/utility/pathfinding/ThreePostGoal
│  └─ utility/
│     ├─ CourseOpModes                    - 四项固定训练
│     ├─ CourseTuning  CourseTuningInputs - 申请、回执与报文输入
│     ├─ TuningOpModes                    - 专用调参菜单
│     └─ ResponseOpModes  SysIdOpModes  WheelRadiusOpMode
└─ pathplanning/
   ├─ RoutePlanner                        → planner/，移出装配和几何算法
   ├─ RouteTrajectoryGenerator            → planner/TrajectoryGenerator
   ├─ GatedTrajectoryFollower             → follower/
   ├─ TrajectoryConstants                 → input/TrajectoryConfig
   └─ pathloader/ChoreoPathLoader         → input/ChoreoWaypoints
```

```text
提案
src/main/java/frc/robot/
├─ Robot                                   ~ 菜单筛选、恢复和记录
├─ RobotContainer                          ~ 连接图、规划器、本车依赖和目标，删除调参服务
├─ PathfindingAssembly                     + 配置标称参数、搜索和预热，交出本车依赖
├─ controls/ControlBindings                ~ Back 使用同一地图目标
├─ field/
│  ├─ FieldAssembly                         ~ Grid 实现 NavigationGrid，实车和 SIM 共用选图校验
│  ├─ FieldConstants                        ~ 同一配置读取 world 与 robotCourse
│  ├─ FieldDefinition                       = 场地定义、桩位与方向
│  ├─ FieldGeometry                         ~ 线段距离原式移至 NavigationGrid
│  └─ FieldTransforms                       ~ 只去固定轨迹换边
├─ subsystems/power/PowerManager           ~ evaluate → updateProtection
├─ opmode/
│  ├─ RobotOpMode                           = 唯一根图生命周期
│  ├─ teleop/DriverTeleop                   = 手动
│  └─ utility/
│     ├─ ResponseOpModes                    ~ 三项响应共用，删桌面限定注释
│     ├─ SysIdOpModes                       = 八项辨识
│     ├─ WheelRadiusOpMode                  = 轮径
│     └─ pathfinding/
│        ├─ PathfindingOpModes              ← 单点、三桩共用调度，三桩读两个 Tunable
│        └─ ThreePostGoal                   ← 原 PracticeRoutes，三桩门序与净距规则
├─ commands/drive/
│  ├─ PathfindToPose                        ~ 唯一寻路命令，启动读一次反馈
│  ├─ DriveCommands                         ~ 收回对位自己的 1 s 超时，保留 Motion
│  ├─ AssistDriveAlongLine                  = 沿线
│  ├─ CharacterizeDrive                     = SysId
│  ├─ DirectDriveToPose                     = 对位
│  ├─ DriveResponse                         ~ 同一完整练习场和反馈保护，改文件头
│  ├─ DriveWithHeading                      = 保向
│  ├─ TeleopDrive                           = 手动驾驶
│  └─ WheelRadiusCalibration                = 轮径
└─ pathplanning/
   ├─ AGENTS.md                             ~ 公开入口与原始输入边界
   ├─ execution/
   │  ├─ MotionChecks                       + 起点、实测、参考、偏差和停稳的判据
   │  ├─ GateActions                        + 按完整门序绑定动作、许可与撤回
   │  └─ ExecutionLog                       + 预览、进度、拒因与同步用时
   ├─ input/
   │  ├─ RouteGoal                          + 单点或门序，含区间约束和通行规则
   │  ├─ NavigationGrid                     + 只读几何查询，隔离 FieldAssembly
   │  ├─ TrajectoryConfig                   ← 标称参数、物理限制和通用门容差
   │  └─ ChoreoWaypoints                    ← v3 编辑点与约束的读取、缓存和恢复
   ├─ planner/
   │  ├─ RoutePlanner                       ← 公开 start / readInputs / poll / cancel
   │  ├─ TrajectorySegment                  + 公开结果，门、预览、方向与按相位采样
   │  ├─ GridSearch                         + 搜索输入、格子余量、候选和一次刷新
   │  ├─ GatePathBuilder                    + 按顺序接门，在停车门切段
   │  ├─ TrajectoryGenerator                ← 定时、自转、预检，交付第一段
   │  └─ SpeedProfile                       + 制动、弯速、正推、削峰
   └─ follower/
      ├─ GatedTrajectoryFollower            ← 公开 step，独占相位与持稳进度
      └─ TrajectoryVelocity                 + 反馈、限速与制动，只有不可变增益
```
按 `commands/drive + opmode/{auto,utility} + pathplanning` 和新装配统计 Java 文件。当前 26，提案 30。按移动改名不重复计，删 7 加 11。计根模式和 Teleop 为 28 → 32。再含场地 5 份和 4 处外围为 37 → 41。比 r8 少三份试调类。通用库仍有输入 4、规划 6、跟随 2、执行 3。保留场地、资产和已有选项名中的 `practice`，不创建 `frc.robot.practice`。

- 同层按角色命名。`<用途>OpMode(s)` 是菜单，复数表示同文件注册多项，`<任务>Goal` 是具体任务。`RouteGoal` 是要求，`RoutePlanner` 负责规划，`TrajectorySegment` 是下一停车段。执行包里的文件直接叫检查、动作和记录，避免每个名字都重复 Pathfinding。
- 100–250 行是优先目标。[完整草稿测量](research.md#按改后方法复查)训练入口 148 行，命令 362 行，其中前两个方法连读 34 行。保留一份本车拒因与取消顺序。规划器 199 行，建轨 233 行，检查 96 行，动作 65 行。跟随、接门、搜索预计各 180–250 行，解析、速度、记录约 90–200 行。短装配不补行数。
- `Gate / Sample` 是段的只读值，段的构造器私有，`Timed` 与工厂方法包内可见。`Leg / Section` 只服务建段，`Gains` 属于配置，`Step` 属于跟随器。库只公开调用者需要的入口，不增加统一转发类。
- 原 `AutoFactory` 去掉固定登记后，预热归装配，选目标归调用者。Back 也能直接用同一构造器。再包一层 `start / poll / step` 的门面会增加跳转或遮住发速条件。

## 把机器人接到库上

原 [RoutePlanner.create](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RoutePlanner.java#L185) 要知道 Mode、场地和 Drive。[TrajectoryConstants](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/TrajectoryConstants.java#L23) 从 Drive 读增益，生成器另取加速度。在 `PathfindingAssembly.createPlanner` 一处把本车翻译为数据。`TrajectoryConfig.fromDriveLimits` 只收库类型和数值，按原轮力、质量、惯量及半径公式算 `limits()`，代替 `SpeedProfile.Model`。14 s 是机器人传入的任务预算。

```java
// PathfindingAssembly。Search 持有延迟创建的唯一 LocalADStar。
public static RoutePlanner createPlanner(Mode mode, NavigationGrid grid, Drive drive) {
  var chassis = drive.driveModel();
  var config = TrajectoryConfig.fromDriveLimits(
      Drive.robotConfig(chassis), chassis.maxVelocity(), chassis.maxOmega(),
      chassis.maxSteerRate(), Drive.HEADING_ACCELERATION,
      new Gains(Drive.TRANSLATION_KP, Drive.HEADING_KP), ROUTE_TOTAL_SECONDS);
  Pathfinder search = null;
  if (grid.ready() && mode != Mode.REPLAY) search = Search.INSTANCE;
  var planner = new RoutePlanner(grid, config, search);
  if (search != null) {
    var sample = planner.warmUp();
    new GatedTrajectoryFollower(sample, config, config.gains())
        .step(0, Pose2d.ZERO, new ChassisVelocities());
  }
  return planner;
}
```

[RobotContainer.create](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/RobotContainer.java#L198) 在原位置用 `FieldAssembly.loadGrid(mode, layout)`，把这张图与 `PathfindingAssembly.createPlanner(mode, grid, drive)` 一起交给 `Modules`。`RobotContainer` 构造器只连线。下面五个参数由两项训练和 Back 共用。现在只写一次，测试可照旧注入 `PathfindingRig`。

```java
// RobotContainer 构造器。原 autoFactory、courseTuning 两处都撤掉。
planner = modules.planner();
pathfinding = new PathfindingAssembly(drive, poseState, this::alliance, now(), planner);
grid = modules.grid();
mapGoal = RouteGoal.toPose(PathfindingOpModes.MAP_GOAL, grid.goal());
threePostGoal = ThreePostGoal.load(grid, new ChoreoWaypoints());
lights.installPersistent(this::alliance, poseState::healthy, poseState::precise);
ControlBindings.install(controls, field, lights, superstructure, pathfinding, mapGoal);
```
`PathfindingAssembly` 是装配记录，字段为 `drive / poseState / alliance / clock / planner`，不存目标或运行进度。`ControlBindings.install` 从同一装配拿原依赖。调度前 `drive.publishState()` 紧接 `planner.readInputs()`。`navigationGrid()` 直接向响应命令返回 `grid`，避免从 `planner.map()` 向下转型。装配测试须确认 `modules.grid() == planner.map()`，目标、检查、搜索与响应使用同一对象。`FieldAssembly.Grid implements NavigationGrid`，库只需要以下查询。

```java
public interface NavigationGrid {
  boolean ready();
  boolean matches(String layout);
  int rows();
  int columns();
  Translation2d cellCenter(int column, int row);
  boolean sharesGridCell(Translation2d a, Translation2d b);
  boolean isCellFree(int column, int row);
  boolean isCellFree(Translation2d point);
  boolean isSegmentFree(Translation2d a, Translation2d b);
}
```
`matches(layout)` 由原图的 `matches(layout, "")` 校验就绪、布局和完整场地。短程不匹配三桩。没有 `goal / definition / posts / directions / course`。原 [distanceToSegment](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/field/FieldGeometry.java#L26) 移为这个接口的静态几何方法，上面只列实例查询。保留退化线段分支和原测试。无第二份栅格、地图副本或转发适配器。

## 从真实输入到两种目标

[原 PracticeRoutes.threePost](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/auto/PracticeRoutes.java#L37) 计算切向与软桩净距。[原 RoutePlanner.canTraverse](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RoutePlanner.java#L247) 再判空决定是否查桩。现在由 `opmode/utility/pathfinding/ThreePostGoal` 解释任务规则。单点直接用 `grid.goal()`，短程和年度照旧可用，不需三桩文件。
`PathfindingOpModes.MAP_GOAL` 和 `ThreePostGoal.NAME` 是 `practice-pathfind` 和 `practice-three-post`。两台车均打包菜单类。选图决定是否显示三桩，地图有效才装 Back。[三项响应](examples/DriveResponse.md)在两端保留同一入口与保护。[部署、菜单和回放](examples/TunableDouble.md#实车与仿真共用一条路径)。

```java
// opmode/utility/pathfinding/ThreePostGoal
public static RouteGoal load(Grid grid, ChoreoWaypoints editor) {
  var unavailable = RouteGoal.through(NAME, "", List.of());
  if (!grid.matches(FieldAssembly.PRACTICE)) return unavailable;
  var gates = editor.load(NAME);
  var field = grid.definition();
  if (gates.isEmpty() || field.posts().size() != 3 || field.directions().size() != gates.size())
    return unavailable;
  var tangents = field.directions().stream().map(Rotation2d::fromDegrees).toList();
  BiPredicate<Translation2d, Translation2d> clear = (a, b) -> {
    if (!inside(a, field.bounds()) || !inside(b, field.bounds())) return false;
    for (var post : field.posts()) {
      if (NavigationGrid.distanceToSegment(post, a, b) < CLEARANCE_METERS + field.postRadius())
        return false;
    }
    return true;
  };
  return RouteGoal.through(NAME, FieldAssembly.PRACTICE, gates, tangents,
      excludedCells(grid, clear), clear);
}
// pathplanning/input/RouteGoal。toPose 和普通门序的额外判据恒为真。
public boolean canTraverse(NavigationGrid map, Translation2d a, Translation2d b) {
  return map.isSegmentFree(a, b) && allowsSegment.test(a, b);
}
```

**原始数据和路线决定分开。** [practice.properties](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/resources/frc/robot/field/practice.properties#L12) 的桩位、半径、边框与方向数组仍随 `Pathfinding/Map/Practice` 恢复。[FieldDefinition.navigation](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/field/FieldDefinition.java#L156) 保留既有格式校验，未承诺整个 `field` 无赛季数据。只有 `ThreePostGoal` 把角度逐项配给门，选择软桩净距、排除格和通行判据。以后增加路线别给 `Navigation` 逐条增加字段，新增任务数据从对应任务的记录输入取。

**同一条线，两种答案。** [现有测试](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/pathplanning/RoutePlannerTest.java#L182)从 (1.1, 5) 连到 (3, 5)，原图允许。三桩第一根桩 (2, 5) 距线段 0 m，小于 `hypot(0.45, 0.45) + 0.05 + 0.12 ≈ 0.8064 m`，必须拒绝。这是策略模式在本项目的落点。格心排除提示和连续验线用同一个 `clear`。建门、预检、[运行中三条线](examples/MotionChecks.md#资格检查与运动历史)共用 `canTraverse`。库既不知道桩名，任务也不能把占用格放行。

[现有编辑点读取](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/pathloader/ChoreoPathLoader.java#L56)改由 `ChoreoWaypoints.load` 按名缓存。只在完整练习图上加载。实车和 SIM 读部署目录的编辑文件，`Logger.hasReplaySource()` 为真时只恢复源输入。两者均经 `Logger.processInputs` 后再解析，保留原文或读取错误。`RouteGoal` 复制点列、切向和格心。外部单点先验有限、可通行，地图终点沿用 `FieldAssembly` 的开局校验。空门序只能作为无效任务。单点的 `lastGateNumber()` 为 1。见[接入代码与三门动作](examples/GateActions.md)和[真实调用顺序](examples/PathfindToPose.md#把一趟车走完)。

## 执行包该不该知道机器人

| 打算改什么 | 谁作决定 | 哪些地方保持原样 |
| --- | --- | --- |
| 改接管、蓝方准入、失去定位或取消原因 | `PathfindToPose.ongoingIssue / cancellationReason` 直接读本车，预览和启动共用 `startIssue` | 不把队号、联盟许可或手柄接口传进几何算法 |
| 加一种通用执行检查 | [MotionChecks](examples/MotionChecks.md) 给出判据，命令在采样前或输出前明确写出失败出口 | 不加检查链、优先级列表或新调度器。故障优先级跟源码顺序一致 |
| 第一门请求电梯并等许可 | [任务注册 onGate / releaseWhen / monitor](examples/GateActions.md#交付放行与替换)，`GateActions` 保存绑定，命令在 `deliverGate / holdAtStop` 交付和等待 | 不改跟随器。许可可查多次，动作只发一次 |
| 增加记录 | `ExecutionLog.record…` 消费本拍数据，`beginStep / endStep` 配对 | 不重采样、不读设备、不控制是否发速 |
| 换来源、换赛季或换搜索 | 同格式就在任务侧生成 `RouteGoal`。下一赛季具体规则归其任务，通用格式才进 `input`。换搜索在装配传入原生 `Pathfinder` | 任务不进 `field` 或库。搜索仍由 `GridSearch` 验收，不改命令 |
| 改一趟的运行策略 | 一段结束后等待或继续、统一超时和故障处置看 `PathfindToPose`，多趟先后、循环与分支写在 OpMode 的 Java 协程 | 不另建 Executor、Run 或策略层。若将来确有不同的 Drive 占有和取消语义，再评独立命令 |

## 方法索引

| 从哪一问进入 | 要读的完整方法 | 用到的模式与状态归属 |
| --- | --- | --- |
| 训练谁启动？ | [两个构造器 → start](examples/PathfindingOpModes.md#菜单和-back-分别怎么接入) | 共享调度模板。只有三桩持有两项可同时调整的原生 Tunable，停用或切出释放 |
| 整车怎样动？ | [run → awaitRoute → followSegment → holdAtStop → onExit](examples/PathfindToPose.md) | Command 占有 Drive。协程保留已放行门号，时钟、结果留在一次运行中 |
| 谁判断通过？ | [startIssue、advanceMotion、advanceReference](examples/MotionChecks.md) | 检查只记前一实测与参考。交付在命令，许可可反复查询 |
| 候选怎样成为段？ | [start、poll、appendIfValid、validateAllAndBuildFirst](examples/RoutePlanner.md) | 门面隔离搜索。逐步建造只在成功时追加，拒绝不污染下一拍。窗口、请求号归 planner |
| 改点速从哪下手？ | [timeLiveGoal、timeSection 和制动反推](examples/TrajectoryGenerator.md) | 逐段新建原生点，明写两种限速顺序，放行后按实测重算 |
| 谁保管进度？ | [sample、step 和速度上限](examples/GatedTrajectoryFollower.md) | 每段独立的相位、门下标、持稳和上一指令。`Step` 同时带本拍采样和过门结果 |
| 改参数看哪里？ | [readFeedback → step → recordReference](examples/TunableDouble.md#从启动到采用) | 任务只提供一次数值。跟随器只用不可变增益。[回放菜单](examples/TunableDouble.md#回放怎样恢复菜单) |
| 保护改动在哪里？ | [updateProtection](examples/PowerManager.md) | 只改方法名和调用点。发布顺序不动 |

## 去掉专用试调协议

[逐个文件与行号](examples/TunableDouble.md#删除哪些文件改哪几行调用)列出 8 份删除和保留文件的调用改动。`CourseTuningReceipt` 仅在 r8 提议过，取消新增。
