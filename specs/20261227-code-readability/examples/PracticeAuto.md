# 两项练习各自预览和调度

[方法索引](../plan.md#方法索引) · [验证](../test-plan.md) · [本轮前的设计对照](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/PathfindingOpModes.md)

原先 [PathfindingOpModes](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/src/main/java/frc/robot/opmode/utility/pathfinding/PathfindingOpModes.java) 把两项练习登记成 Utility。读者找 Auto 时看不到这两条路。现在打开 [opmode/auto](../../../src/main/java/frc/robot/opmode/auto) 就能分清哪项任务提供哪种目标。

## 菜单和 Back 分别怎么接入

打开[单点 Auto](../../../src/main/java/frc/robot/opmode/auto/PracticeNavigateToGoalOpMode.java)，从上到下就是创建命令、预览、启动和清理。`super.start()` 先调度唯一根图。停车坐标只写在这里，单点使用标称增益。

```java
@Autonomous(name = PracticeNavigateToGoalOpMode.NAME)
public final class PracticeNavigateToGoalOpMode extends RobotOpMode {
  public static final String NAME = "practice-pathfind";

  private final PathfindToPose command;

  public PracticeNavigateToGoalOpMode(Robot robot) {
    super(robot);
    command = new PathfindToPose(container.pathfinding(), NAME, target(container.navigationGrid()));
    command.requirePracticeStation();
  }

  public static Pose2d target(NavigationGrid map) {
    if (map.matches(FieldAssembly.PRACTICE)) {
      return new Pose2d(15.2, 4.0, Rotation2d.ZERO);
    }

    return new Pose2d(7.25, 4.05, Rotation2d.ZERO);
  }

  @Override
  public void disabledPeriodic() {
    command.preview();
  }

  @Override
  public void start() {
    super.start();
    Scheduler.getDefault().schedule(command);
  }

  @Override
  public void close() {
    command.clearPreview();
  }
}
```

三桩也直接继承 [RobotOpMode](../../../src/main/java/frc/robot/opmode/RobotOpMode.java)。选中时用原生 `Tunables.addDouble` 发布参数，启动时[读取一次](TunableDouble.md#从启动到采用)，关闭时撤掉两项。两项 Auto 在各自的命令里明确等待、发速和停车。只有[多点命令](PathfindToPose.md#多点才处理停车续段)接收门序，逐段前进。

[Back 的绑定](../../../src/main/java/frc/robot/controls/ControlBindings.java) 直接给同一命令实测驾驶输入。放开交给 `whileTrue` 取消，手动接管在当前控制链停车。

```java
var map = pathfinding.planner().map();

if (map.ready()) {
  var target = PracticeNavigateToGoalOpMode.target(map);
  controls.enablePathfind();
  new Trigger(() -> controls.assist() == Assist.PATHFIND)
      .whileTrue(
          new PathfindToPose(pathfinding, PracticeNavigateToGoalOpMode.NAME, target, controls));
}
```

## 走一次三桩

1. [RobotContainer](../../../src/main/java/frc/robot/RobotContainer.java) 装配地图和规划器。选择三桩才由 OpMode 读 `.traj`，有软桩时按地图推导切向。
2. 选中 [PracticeThreePostOpMode](../../../src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java) 才发布两个原生 Tunable。禁用预览只显示目标和就绪情况，不提交动作。
3. `start` 先启动唯一根图，取两项反馈交给 `PathfindThroughPoses`，随后调度命令，进入[多点执行循环](PathfindToPose.md#多点才处理停车续段)。三桩穿过 16 个门，车头累计旋转六圈。
4. 取消后由调度器执行命令清理，关闭入口清预览并撤销 Tunable 发布。再次选择会重新读取实测状态，门号从 0 开始。

每次构造只读取一份门序，预览和实跑共享，点序仍只维护在 Choreo。下面是[入口代码](../../../src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java)。

```java
public PracticeThreePostOpMode(Robot robot) {
  super(robot);
  var pathfinding = container.pathfinding();
  var grid = container.navigationGrid();
  var gates = ChoreoWaypoints.load(NAME);

  command =
      new PathfindThroughPoses(pathfinding, NAME, withTangents(gates, grid), grid::clearsPosts);
  command.requirePracticeStation();

  if (!Logger.hasReplaySource()) {
    var defaults = pathfinding.planner().config();
    xy = Tunables.addDouble(XY, defaults.kpXy());
    heading = Tunables.addDouble(HEADING, defaults.kpHeading());
  }
}
```

`withTangents` 用最近桩指向门心的半径转 90°。若切向和前一门到后一门的向量点积为负，就反向。首尾用可用的那一段。底盘朝向独立取自编辑点，因此仍能边绕桩边旋转。

## 菜单身份和取消

四场都通过 WPILib 注解发布两个 Auto。预览能看到完整门序。启动前 `MotionChecks.validWaypoints` 按当前网格核门，例如 2025 的第 4、5、12、13 门在禁行格，寻路以 `FAULT` 退出并停车。练习入口调用 `requirePracticeStation`，校验站点、FMS 和急停条件。旧 Utility 名称或编号不做兼容映射。选择错误类型或切换模式不能发车。看[实际 HAL 菜单](../report.md#驾驶站菜单)。

## 两趟谁来串

以后的正式赛题用 `Real…OpMode`。多趟、分支、循环和等待机构在该 OpMode 的 Java 协程里表达。等命令结束后，还要检查需要的门是否真的通过，处理取消、超时和动作拒绝。不能仅凭协程恢复就当作成功。[过门通知](GateEvents.md)展示一条具体请求。
