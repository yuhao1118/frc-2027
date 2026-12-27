# 同一条三桩，直接调两个反馈值

[返回方案](../spec.md) · [两个 Utility 完整代码](PathfindingOpModes.md#菜单和-back-分别怎么接入) · [验收](../test-plan.md#试调验收) · [PR29 原目标](../../20261226-tunable-trials/spec.md) · r10 已批准

**只选 `practice-three-post`。** 在实车或 SIM 的完整练习场选中任务，保持停用。现场人员和 AI 决定改哪几项、改多少，AI 写入，人启动原任务。第一拍有效跟随后看 `Pathfinding/KpXy` 和 `Pathfinding/KpHeading`，最后看 `Result / Reason` 与偏差。没有写入时两项均为 5 s⁻¹。沿用 [PR29 的可逆调参目标](../../20261226-tunable-trials/spec.md)，不保留专用试次管理和自动选优。

[参数怎么写](#在现场读哪几个数) · [代码怎么取值](#从启动到采用) · [怎样进实车包](#实车与仿真共用一条路径) · [回放怎么做](#回放怎样恢复菜单) · [删改清单](#删除哪些文件改哪几行调用)

## 在现场读哪几个数

| 读者要做的事 | 写入或查看 | 能说明什么 |
| --- | --- | --- |
| 调平移，例如 5.5 | `/Tunables/ThreePost/KpXy/tune`，NT 类型 double | 只影响 X、Y 两个方向的位置反馈 |
| 调航向，例如 4.5 | `/Tunables/ThreePost/KpHeading/tune`，NT 类型 double | 只影响角度反馈，可与平移在同一趟调整 |
| 人启动前看两项 | 上面两个路径的 `/value` | WPILib 收到的数。等新实例回到默认值后再写，核对本趟想要的两个数。不写 `/value` |
| 查这一趟启动读到了什么 | `Pathfinding/Feedback/KpXy` 和 `KpHeading` | 同版回放的原始输入。可能无效，可能没等到跟随 |
| 查控制器实际用到了什么 | `Pathfinding/KpXy` 和 `KpHeading` | 本轮清零后，随有效 `step` 输出，单位 s⁻¹。等路或首拍前取消均为 0 |
| 看车跑得怎样 | `Pathfinding/Stage / ErrorMeters / Passed / Result / Reason`，`Auto/Phase / TargetPose`，实测位姿和速度 | 按本次启动与调度事件截段。核误差、六圈、16 门和停车 |

上表的 `Pathfinding` 和 `Auto` 用日志短名。原始输入在 `/Pathfinding/Feedback/*`，控制输出在 `/RealOutputs/Pathfinding/*` 和 `/RealOutputs/Auto/*`。经 NT 在线查看 AdvantageKit 时再加 `/AdvantageKit` 前缀。`/Tunables` 是独立根路径。

已连到指定实车或 SIM 时，客户端用现有 NT 实例直接写入。下例展示接口，实车具体数值按本车实测与现场授权确定。`pyntcore` 版本沿用 [requirements-agent.txt](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/scripts/requirements-agent.txt#L7)。等待回显和人启动期间保留发布端，收到启动后关闭。若两轴回显不符就保持停用，查实例与发布者。

```python
xy = nt.get_double_topic("/Tunables/ThreePost/KpXy/tune").publish()
heading = nt.get_double_topic("/Tunables/ThreePost/KpHeading/tune").publish()
xy.set(5.5)
heading.set(4.5)
nt.flush()
# 保持连接。人启动后或放弃本次操作时再执行 xy.close() 和 heading.close()。
```

**两个键是独立的。** 上例是接口演示。只改一项时只写该项。若人启动时只到第一笔，程序就用当时的 5.5 和 5.0，本趟不追补。没有批量提交或推测意图的协议。看两项回显可避免把一次分批到达误作整组采用。

**回退**　停用后框架销毁运行实例。下拍重选同一菜单时恢复默认。也可以显式写回 5.0，核下趟实际输出。对比前先恢复可比起点。两台车的实测分开记录。

**重复试同一个值**　人启动后关闭本趟发布端。重选后确认默认回显，再新建发布端。一直开着同一个发布端重复写 5.125，本机验证没有更新。只保留一个写入客户端，避免重发或持久发布。普通 NT 数字无法辨别旧客户端主动重发的值。

## 从启动到采用

**改前。** [TuningOpModes](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/utility/TuningOpModes.java#L19) 在启动时创建固定轨迹命令。[FollowTrajectory](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/commands/drive/FollowTrajectory.java#L210) 取值后同拍构造跟随器、宣告采用并可复位起点。这时预览就有总时长。实时寻路的预览只有目标与条件，`Auto/Duration` 和 `Auto/Gates` 都是 0。

<details>
<summary>展开改造前的原码 · 试调入口与固定跟随器创建</summary>

```java
public final void disabledPeriodic() {
  container.autoFactory().preview(option.route);
}

@Override
public final void start() {
  super.start();
  var command = container.autoFactory().command(option.route).forTrial(container.courseTuning());
  Scheduler.getDefault().schedule(command);
}
```

```java
Tuning actual = tuning;
if (trial != null) {
  var selected = trial.take(name, tuning);
  if (selected.isEmpty()) {
    finish(Result.FAULT, Reason.TUNING_REJECTED);
    return;
  }
  actual = selected.get();
}
if (!loadTrajectory(actual)) {
  return;
}
```

```java
follower = new GatedTrajectoryFollower(trajectory, TrajectoryConstants.gateConfig(), actual);
if (trial != null) trial.applied(actual);
```

</details>

**改后。** 原 [CourseTuningInputs](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/utility/CourseTuningInputs.java#L34) 用原生 ROBUST 传字符串。这里改成两个原生 `TunableDouble`。原 `CourseTuning/KpXy` 和 `KpHeading` 的实际值移到 `Pathfinding`，在原参考记录处由 `ExecutionLog` 写入 AdvantageKit。原始输入只记两个数。没有自定义输入协议、申请序号、租约、回执、提交按钮或附加调度。

1. `ThreePost` 选中时分别 `TunableDouble.createConfig(base, TunableConfig.of(TunableOption.ROBUST)) → Tunables.publish(key, channel) → channel.set(base)`。注册失败保持缺值，不覆盖或删除他人通道。`close` 只对自己成功注册的键 `Tunables.remove`。
2. [框架](https://github.com/Mechanical-Advantage/AdvantageKit/blob/dad7620d5fdee94bcc7be0ac3f1d56aa3d7ff03c/akit/src/main/java/org/littletonrobotics/junction/LoggedOpModeRobot.java#L617-L714) 在整车周期之后执行 `TunableRegistry.update()`，业务不能补调。写入同拍启动可能仍读到前一值。人等两轴回显正确再启动。停用预览仅判启动条件。
3. `PathfindingOpModes.start → RobotOpMode.start → schedule(command)`。调度器在本轮定位发布后执行 [`startFromMeasurement`](MotionChecks.md#预览和启动共用一次资格判断)。`readFeedback.get()` 仅调用一次。三桩读 `xy.get() / heading.get()`，经 `Logger.processInputs` 记录或恢复，再校验。地图单点与 Back 直接用默认增益。
4. 沿用 [validGains 的数值条件](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/utility/CourseTuning.java#L343)，两值都必须有限且大于零。删除默认值 ±5%、步长和每趟只改一项的限制。等于默认值只用于沿用普通起步流程。非默认组合保留[停用预览连续合格 0.10 s](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/utility/CourseTuning.java#L158)，启动拍重验实测。任一缺值、无效或未满足停稳要求均返回空。无更早运动拒因时为 `FAULT / INVALID_FEEDBACK`，不规划、不按默认值补跑。
5. 同一份不可变 `Gains` 用到任务结束，各段沿用。行驶中写入不改变本趟，不排到下一趟。断站由框架取消。Utility 下接入 FMS 或急停由 `ongoingIssue` 拒绝，蓝方、地图、精定位、有限性、起点、三条线、超时、过门方向、动作与取消照旧。失去作用域先由调度器取消时走 `onExit → onCancel`，两条路径都停车。
6. 交付多圈段当拍停车。下一拍 `step` 有效后，`log.recordReference(step, follower.feedback())` 与目标同拍写入。`feedback()` 从实际做纠偏的 `TrajectoryVelocity` 返回所持增益。首拍 dt 可以为 0，记录值不能证明车已运动。旧日志[两拍相隔约 9.4 ms](../research.md#用旧日志核对发生顺序)，可在中间取消验证零次有效跟随。

**命令只需要一项普通输入。** 构造器保存 `Supplier<Optional<Gains>>`。有驾驶输入的重载固定读默认值。两参数重载供不需要驾驶输入的普通任务用。三桩菜单只传 `this::readFeedback`。无 `Trial` 对象、运行中回调或结束通知。调用位置如下，完整检查与记录分别在 [MotionChecks](MotionChecks.md) 和[主循环](../spec.md#先读唯一的速度出口)。

```java
// PathfindToPose.startFromMeasurement。先保留实际运动拒因。
var issue = startIssue(pose, measured, side);
var gains = readFeedback.get();
if (issue == Reason.NONE && gains.isEmpty()) issue = Reason.INVALID_FEEDBACK;
log.recordStart(pose, planner.requestId(), side, issue.name(), issue == Reason.NONE);
if (issue != Reason.NONE) return fail(issue);
feedback = gains.orElseThrow();
return true;
```

## 试值影响哪些计算

直接把 [progressStep](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java#L268) 中的 `tuning` 全换成试值会改变相位推进律。[单点纠偏余量](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/TrajectoryConstants.java#L41)、削峰窗口和[六圈预留时间](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RouteTrajectoryGenerator.java#L67)也依赖增益。于是“只调反馈”会同时改变参考。所以在以下两处区分标称值与实际反馈。

```java
// GatedTrajectoryFollower.progressStep 的推进率。追赶系数固定用标称值。
double reachableSpeed = alongSpeed + speedGain + model.gains().kpXy() * leadMeters;
double progressRatio = Math.clamp(reachableSpeed / speed, 0, 1);
return dt * progressRatio;
```

```java
// TrajectoryVelocity。该对象只有一份不可变的反馈增益。随后按原顺序制动和限幅。
private ChassisVelocities fieldVelocity(Sample target, Pose2d pose) {
  double x = target.pose().getX() - pose.getX();
  double y = target.pose().getY() - pose.getY();
  double heading = target.pose().getRotation().minus(pose.getRotation()).getRadians();
  return new ChassisVelocities(
      target.vx() + feedback.kpXy() * x,
      target.vy() + feedback.kpXy() * y,
      target.omega() + feedback.kpHeading() * heading);
}
```

横向误差 0.04 m、角差 0.02 rad，前馈均为零。默认原始纠偏 0.200 m/s 和 0.100 rad/s。平移 5.5、航向 4.5 同时生效时是 0.220 m/s 和 0.090 rad/s。相同输入下推进率、建轨和自转预留 0.40 s 不变。实测一变，下一拍相位可以自然不同。

在本机 JDK 25 的无硬件算例中，`Double.MAX_VALUE × 2 rad` 得到正无穷，`Math.clamp` 设上下限 ±0.1 后却得到 0.1。直接用[原角加速度限幅](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java#L365)会把它压回一个看似正常的有限数。沿用原有速度出口的拒绝逻辑，在计算处保留故障信号。

```java
// TrajectoryVelocity.calculate 中，先于制动、平滑和限幅。
var raw = fieldVelocity(target, pose);
if (!isFinite(raw)) return raw;
```

```java
// TrajectoryVelocity 内部，step 在判门之前也用同一判据。
static boolean isFinite(ChassisVelocities v) {
  return Double.isFinite(v.vx) && Double.isFinite(v.vy) && Double.isFinite(v.omega);
}
```

[step](GatedTrajectoryFollower.md#一拍跟随) 遇到这种数值就把它交回命令，不更新过门、持稳或上一条指令。命令第一项 [checks.isFinite(step)](../spec.md#先读唯一的速度出口) 立即报 `INVALID_STATE` 并停车。有效数值继续使用[原速度、加速度、制动与判门](GatedTrajectoryFollower.md#只读制动上限)。

## 实车与仿真共用一条路径

**`COMBAT_A / COMBAT_B / SIM` 都用正常运行路径。** 只有 REPLAY 从源日志取输入。[原生 Utility](https://docs.wpilib.org/en/stable/docs/software/basic-programming/using-utility-mode.html) 由人启动，参数就绪不会自动发车。没有车型白名单、额外开关、调试专用分支或注册协议。

| 从哪里追 | 改动与结果 |
| --- | --- |
| [build.gradle:32–50](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/build.gradle#L32) 和 [gradle/simtest.gradle:124–128](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/gradle/simtest.gradle#L124) | 共用 `stageNavigation(stage, layoutId, shortCourse)`，始终下发选中图和许可证。`layoutId == mapDirectory('practice') && !shortCourse` 时另带 `choreo/practice-three-post.traj`。删 `stageDeploy` 固定 glob，`stageSimDeploy` 的通用复制排除 `choreo/*.traj`，避免重复。短程与年度不带编辑点 |
| [jar:226–251](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/build.gradle#L226) | 移除寻路、三项响应入口和相应源码备份的排除规则。把 `exclude 'navigation/**'` 收窄为仅剔除其他布局的图。保留 `navigation/<deploymentMap>/navgrid.json` 供 `sourceGrid()` 比对。备份与部署仍共享 `deployedFiles` |
| [FieldAssembly:186–200](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/field/FieldAssembly.java#L186) | 删实车直接返回不可用的分支。`mode != Mode.REPLAY` 时读部署图，记录后校验。加载失败阻止寻路，不影响独立驾驶 |
| [ChoreoPathLoader:63](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/pathloader/ChoreoPathLoader.java#L63) | 迁入 `ChoreoWaypoints` 后 `!Logger.hasReplaySource()` 时读部署编辑点，记录后解析。只有匹配的完整练习图调用。任务损坏只拒绝三桩 |
| [RoutePlanner:185–191](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RoutePlanner.java#L185) | [装配](../plan.md#把机器人接到库上) 在 `grid.ready() && mode != Mode.REPLAY` 时取唯一 `Search.INSTANCE` 并预热。官方 [LocalADStar](https://pathplanner.dev/pplib-pathfinding.html) 从同一部署路径读图。工作线程只交候选，主线程验图、择路、跟随和发速 |
| [ControlBindings:100](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/controls/ControlBindings.java#L100) | 地图就绪即绑定同一 `mapGoal`。手柄按住 Back、松开停车、接管退出。原三桩选项仍由场地决定，实车与 SIM 均注册和读取两个 Tunable |

`FieldConstants.DEFAULT_FIELD` 仍是构建选图。[实车短程](DriveResponse.md#短程怎样选择)由同份配置指定。`-PsimWorld`、`-Pcourse` 和模拟输入不改变机器人包。不得把历史布局 ID 中的 `sim-` 前缀解释为寻路权限。[实车验证与同版回放](../test-plan.md#实车调试)单列。

[旧 `loadGrid`](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/field/FieldAssembly.java#L186) 前三行先按运行模式拒绝，后面又判断一次 SIM。现在只在读取外部输入时区分回放。

```java
// FieldAssembly.loadGrid。去掉原来对两种实车模式的提前返回。
public static Grid loadGrid(Mode mode, FieldAssembly layout) {
  var inputs = new MapInputs();
  if (mode != Mode.REPLAY) {
    var path = Filesystem.getDeployDirectory().toPath().resolve(FILE);
    Logger.recordOutput("Pathfinding/MapFile", path.toAbsolutePath().toString());
    inputs.read(layout, path);
  }
  Logger.processInputs("Pathfinding/Map", inputs);
  var map = validate(layout, inputs);
  Logger.recordOutput("Pathfinding/MapReady", map.ready());
  Logger.recordOutput("Pathfinding/MapError", map.error());
  return map;
}
```

## 回放怎样恢复菜单

实车和 SIM 的菜单相同。删 [`container.courseTuning()` 与 `source.simulated()`](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/Robot.java#L60) 后，只需回答“当前是不是完整练习场”。[现有开局输入](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/field/FieldAssembly.java#L69)已用 `Schema / LayoutId` 和短程的 `Course` 给出答案。去掉 r9 拟加的来源字段，菜单不再需要源平台、队号、地图就绪或在线调参状态。

```java
// Robot
@Override
public void addAnnotatedOpModeClasses(Package pkg) {
  super.addAnnotatedOpModeClasses(pkg);
  if (Constants.MODE == Mode.REPLAY) return;
  boolean fullPractice =
      FieldAssembly.PRACTICE.equals(FieldAssembly.selectedLayout(Constants.MODE))
          && !FieldAssembly.selectedShortCourse(Constants.MODE);
  filterPracticeModes(fullPractice);
}

private void restoreMenu() {
  filterPracticeModes(field.fullPractice());
  publishOpModes();
}

private void filterPracticeModes(boolean fullPractice) {
  if (!fullPractice) removeOpMode(RobotMode.UTILITY, ThreePostGoal.NAME);
}
```

同版 REPLAY 恢复 `DriverStation` 的实际模式和选项 ID，再在相同启动拍由 [`FeedbackInputs.fromLog`](PathfindingOpModes.md#菜单和-back-分别怎么接入) 取双精度原始输入。`processInputs` 是现有 [AdvantageKit 输入机制](https://docs.advantagekit.org/data-flow/recording-inputs/io-interfaces/)。任一项缺失或类型错误时拒绝缺损日志。存在的 NaN 要重演拒绝发车，不能补默认值。WPILOG 沿用变化量记录，持续同值不要求每趟都出现新的数据包。回放不建 Tunable、不读当前 NT、编辑文件、元数据或前次输出，不启动搜索。场地、地图、门序、搜索候选和启动数值分别走自己的原始输入。

[WPILib 操作说明](https://docs.wpilib.org/en/latest/docs/software/basic-programming/opmodes.html)将 Utility 单独选择，比赛流程使用 Auto 和 Teleop。[注解 API](https://github.wpilib.org/allwpilib/docs/2027/java/wpilib.core/org/wpilib/opmode/package-summary.html)用于核对名称。实际 ID 和先后按本项目锁定的版本核验。

| 选项 | 原 Auto ID（十六进制） | 拟议 Utility ID | 适用场地 |
| --- | --- | --- | --- |
| `practice-pathfind` | `01ffffffac77f3b0` | `03ffffffac77f3b0` | 练习、短程和年度。实车与 SIM 相同 |
| `practice-three-post` | `01ffffffd9d84f41` | `03ffffffd9d84f41` | 完整练习场，实车与 SIM 均可 |

复用 [Robot 现有筛选](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/Robot.java#L42)。子包扫描不需手工注册。[三项响应](DriveResponse.md#三项响应怎样进入实车)在两端都注册。地图不可用、起点不合法等仍在命令中拒绝。

- WPILib `2027.0.0-alpha-8` 的 `OpModeRobot.java:408–466,609–709,750–765`、`DriverStationBackend.java:1554`、`OpModeOption.java:58–59` 和 `ControlWord.java:77–96`。用本机同版 HAL 的 `OpModeOption.makeId(mode, name.hashCode())` 核表。12 个独立 Utility 加上述两个共 14 个，ID 互异，写回 ControlWord 模式和 ID 一致。完整练习场共 14 项，短程和年度去掉三桩后 13 项。Teleop 不冲突。旧 Auto ID 不能映射新入口。生产不写死 ID，`group` 只影响展示。未启动驾驶站。
- `BindingScope.java:32–40,85–88` 和 Commands v3 `Scheduler.java:574–583,829–841,864–872`。区分根图取消、作用域变化与停用。切换检查完整 ID，不能只比较 `RobotMode`。
- `Pathfinding/Source=UTILITY`，`Auto/Name=practice-three-post` 表示目标，所选入口看 `DriverStation/OpMode`。Back 的 Source 为 `TELEOP`，驾驶站枚举是 `TELEOPERATED`。

## 删除哪些文件，改哪几行调用

以下为当前工作区原码的行号。文件归属按本次变更计一次，不把未创建的草稿算进删除量。

| 整份删除的文件 | 行数 | 原职责如何处理 |
| --- | ---: | --- |
| [CourseTuning.java](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/utility/CourseTuning.java) | 436 | 窗口、资格、签收、超时、回执和 JSON 全部退出。驾驶安全仍在命令 |
| [CourseTuningInputs.java](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/utility/CourseTuningInputs.java) | 125 | 移除 `Course/Request`、修订号及身份报文。只留启动的两个值 |
| [TuningOpModes.java](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/utility/TuningOpModes.java) | 51 | 删三项固定试调。r8 两个三桩试调菜单和 `CourseTuningReceipt.java` 都不创建 |
| [CourseTuningTest.java](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/opmode/utility/CourseTuningTest.java) | 495 | 删除协议用例。原路径测试承接边界与实际取值 |
| [TuningChecks.java](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/course/TuningChecks.java) | 233 | 删回执判读。用现有三桩场景看实测与结果 |
| [TuningScenarios.java](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/course/TuningScenarios.java) | 232 | 删试次、冲突、过期等专用输入 |
| [tune_course.py](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/scripts/tune_course.py) | 963 | 不再申请、续租或自动试跑。AI 用现有 NT 客户端 |
| [course_score.py](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/scripts/course_score.py) | 265 | 删固定轨迹重采样与三轮、五轮选优。保留通用日志查询 |

合计生产 612 行、测试 960 行、脚本 1,228 行，共 **2,800 行**。这是专用文件原始长度，未扣除必要的新代码。下列改动另计。

| 当前调用 | 处理 |
| --- | --- |
| [Robot.java](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/Robot.java#L49) 10–11、49–70、127 | 去 import、`supported / UTILITIES / container.courseTuning()` 和 `CourseTuningSchema`，删除响应裁剪，只按完整练习场筛三桩 |
| [RobotContainer.java](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/RobotContainer.java#L295) 14、110、150、272–274、296、330 | 删除导入、字段、构造、访问器、周期读取及关闭项。第 295 行 `drive.publishState()` 后紧接 297 行 `planner.readInputs()` |
| [FieldAssembly.java](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/field/FieldAssembly.java#L65) 65–67、186–200 | 按部署配置或 SIM 参数选短程，两车都可读本地图。保留 69–114 的开局输入格式 |
| [FollowTrajectory.java](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/commands/drive/FollowTrajectory.java#L55) 55–60、73、85–89、188–196、241、255–259、298、313 | 随固定跟随器整份删除。`Trial / forTrial / take / applied / allowed / ended` 全部不迁移 |
| [原三桩入口](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java#L14) 与 [PathfindToPose](../../../src/main/java/frc/robot/commands/drive/PathfindToPose.java) | 在 `ThreePost` 中注册、释放并传 `this::readFeedback`。命令启动时调用一次，跟随记录加 `follower.feedback()` |
| [SimScenario.java](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/SimScenario.java#L69) 13–14、69–80、250–269 | 删两导入、`tuning` 构造和五个专用场景，清理不再使用的导入 |
| [gradle/simtest.gradle](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/gradle/simtest.gradle#L168) 168–170、198 | 120 s 分支只留 `arena-endurance`，删旧试次的 180 / 300 s 和 1536m，保留短程参数与共用 course 源集 |

[本机原生接口核验](../research.md#为什么选三桩在线试调) · [其余固定退役与验收](../test-plan.md#固定路线退役清单)
