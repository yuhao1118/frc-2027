# 训练放在 Utility，一次寻路交给 Drive 命令

[返回方案](../spec.md) · [装配和目标](../plan.md#把机器人接到库上) · [执行与取消](PathfindToPose.md) · [直接调两项反馈](TunableDouble.md) · r10 已批准

**选哪一趟、先后顺序和失败后还做不做，读 OpMode。怎样把车从实测起点开到一个目标并安全交还，读 Command。** 一趟三桩包括 16 道门。中间不能交还 Drive 再抢回，也不该为每个门重开 14 s 预算。所以一趟是一个 `PathfindToPose`，每道门只是输入。

| 在场边要改什么 | 只从这里进入 | 判断依据 |
| --- | --- | --- |
| 换练习目标 | `opmode/utility/pathfinding/PathfindingOpModes` | 选地图或三桩，启动后都调度同一条命令 |
| 改三桩的净距要求、切向匹配 | 同包 `ThreePostGoal.load` | 只定义训练目标，不能启动、取消或占用机构 |
| 改平移、航向或两项反馈 | [`ThreePost.readFeedback`](TunableDouble.md#从启动到采用) | 选中时注册两个原生数值，启动时读取一次 |
| 改接管、过门和故障停车 | `commands/drive/PathfindToPose.run` | 两项训练与驾驶员 Back 共用 |

## 菜单和 Back 分别怎么接入

[三桩菜单](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/auto/PracticeThreePostOpMode.java#L14)今天用 `container.autoFactory().threePost()`。展开后才知道缺文件会得到怎样的目标，谁为命令提供了状态与时钟。以下三个方法在[原工厂](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/auto/AutoFactory.java#L90)中。

<details>
<summary>展开改造前的原码 · AutoFactory 的三个动态入口</summary>

```java
  public PathfindToPose pathfind(Request request) {
    return new PathfindToPose(drive, poseState, alliance, clock, planner, null, request);
  }

  PathfindToPose threePost() {
    if (threePost == null) return pathfind(new Request(PracticeRoutes.THREE_POST, "", List.of()));
    return pathfind(threePost);
  }

  PathfindToPose pathfind() {
    return new PathfindToPose(drive, poseState, alliance, clock, planner);
  }
```

</details>

沿用 [SysIdOpModes](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/utility/SysIdOpModes.java#L14) 与 [ResponseOpModes](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/utility/ResponseOpModes.java#L24) 的注解组织。**先读父类的启动模板，再看两个目标。** 地图入口直接用默认值。只改三桩时看 `ThreePost`，它末尾的两个字段只把原始值送入 AdvantageKit，不能调度命令。原两项各 35 行，新稿 148 行，多出的职责覆盖了原来独立存在的试调入口、注册、校验和回放中的必要部分。

```java
// 地图目标和三桩各跑一趟。预览不发车，人的启动操作才调度命令。
// 三桩在启动时读取两项反馈。切出后释放自己注册的参数。
package frc.robot.opmode.utility.pathfinding;

import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.Robot;
import frc.robot.commands.drive.PathfindToPose;
import frc.robot.opmode.RobotOpMode;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.input.TrajectoryConfig.Gains;
import java.util.Optional;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.LogTable.LoggableType;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Utility;
import org.wpilib.tunable.TunableConfig;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.TunableOption;
import org.wpilib.tunable.Tunables;

public abstract class PathfindingOpModes extends RobotOpMode {
  public static final String MAP_GOAL = "practice-pathfind";
  private final PathfindToPose command;
  protected final Gains defaults;
  protected double readySince = Double.NaN;

  private PathfindingOpModes(Robot robot, RouteGoal goal) {
    super(robot);
    defaults = container.pathfinding().planner().config().gains();
    command = new PathfindToPose(container.pathfinding(), goal, this::readFeedback);
  }

  @Override
  public final void disabledPeriodic() {
    if (!command.preview() || !RobotState.isDisabled()) {
      readySince = Double.NaN;
    } else if (Double.isNaN(readySince)) {
      readySince = container.now().getAsDouble();
    }
  }

  @Override
  public final void start() {
    super.start();
    Scheduler.getDefault().schedule(command);
  }

  @Override
  public void close() {
    command.clearPreview();
  }

  protected Optional<Gains> readFeedback() {
    return Optional.of(defaults);
  }

  @Utility(name = MAP_GOAL, group = "Pathfinding")
  public static final class MapGoal extends PathfindingOpModes {
    public MapGoal(Robot robot) {
      super(robot, robot.container().mapGoal());
    }
  }

  @Utility(name = ThreePostGoal.NAME, group = "Pathfinding")
  public static final class ThreePost extends PathfindingOpModes {
    private static final String XY = "ThreePost/KpXy";
    private static final String HEADING = "ThreePost/KpHeading";
    private final FeedbackInputs inputs = new FeedbackInputs();
    private TunableDouble xy;
    private TunableDouble heading;

    public ThreePost(Robot robot) {
      super(robot, robot.container().threePostGoal());
      if (Constants.MODE != Mode.REPLAY) {
        xy = publish(XY, defaults.kpXy());
        heading = publish(HEADING, defaults.kpHeading());
      }
    }

    @Override
    protected Optional<Gains> readFeedback() {
      if (Constants.MODE != Mode.REPLAY) {
        if (xy != null) inputs.kpXy = xy.get();
        if (heading != null) inputs.kpHeading = heading.get();
      }
      Logger.processInputs("Pathfinding/Feedback", inputs);

      if (!validGain(inputs.kpXy) || !validGain(inputs.kpHeading)) return Optional.empty();
      var gains = new Gains(inputs.kpXy, inputs.kpHeading);
      if (gains.equals(defaults)) return Optional.of(defaults);

      // 改过反馈时，只有停用预览连续合格才采用本次组合。
      double now = container.now().getAsDouble();
      if (now >= readySince + TrajectoryConfig.SETTLE_STABLE_SECONDS) return Optional.of(gains);
      return Optional.empty();
    }

    private static boolean validGain(double value) {
      return Double.isFinite(value) && value > 0;
    }

    private static TunableDouble publish(String key, double base) {
      var channel = TunableDouble.createConfig(base, TunableConfig.of(TunableOption.ROBUST));
      if (!Tunables.publish(key, channel)) return null;
      // 首次发布可能读到上一个客户端留在 /tune 的值。
      channel.set(base);
      return channel;
    }

    @Override
    public void close() {
      super.close();
      if (xy != null) Tunables.remove(XY);
      if (heading != null) Tunables.remove(HEADING);
      xy = null;
      heading = null;
    }

    private static final class FeedbackInputs implements LoggableInputs {
      double kpXy = Double.NaN;
      double kpHeading = Double.NaN;

      @Override
      public void toLog(LogTable table) {
        table.put("KpXy", kpXy);
        table.put("KpHeading", kpHeading);
      }

      @Override
      public void fromLog(LogTable table) {
        kpXy = read(table, "KpXy");
        kpHeading = read(table, "KpHeading");
      }

      private static double read(LogTable table, String key) {
        var raw = table.get(key);
        if (raw == null || raw.type != LoggableType.Double)
          throw new IllegalArgumentException("三桩反馈记录缺失或类型不符 " + key);
        return table.get(key, Double.NaN);
      }
    }
  }
}
```

`TrajectoryConfig` 沿用一对不可变数值 `public record Gains(double kpXy, double kpHeading) {}`。两值都须为有限正数。`equals` 比较内容，确认两值都是默认值时直接走普通启动。改几项、改多少由现场人员与 AI 决定。构造只保存 `this::readFeedback`。首次调度才调用，派生类此时已构造完成。模板固定预览与启动，只有三桩覆盖读取与释放。`readySince` 只用来判定非默认值启动前是否连续停稳。默认运行仍走[同一套起步检查](MotionChecks.md#预览和启动共用一次资格判断)。

**手柄走原绑定。** [ControlBindings.install](../../../src/main/java/frc/robot/controls/ControlBindings.java) 初始化时拿到同一地图目标。驾驶员触发一次寻路，只用默认值。图不可用则不装 Back 寻路。

```java
// ControlBindings.install
if (pathfinding.planner().map().ready()) {
  controls.enablePathfind();
  var command = new PathfindToPose(pathfinding, mapGoal, controls);
  new Trigger(() -> controls.assist() == Assist.PATHFIND).whileTrue(command);
}
```

## 走一次三桩

1. [Robot.addAnnotatedOpModeClasses](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/Robot.java#L42) 先扫注解，按启动配置筛选。此时没有容器。REPLAY 先恢复开局输入，再裁剪并重新发布。
2. [RobotContainer](../plan.md#把机器人接到库上) 装配图、规划器、两个目标。完整练习图才读 Choreo。缺文件给同名无效门序，启动拒绝，绝不能改走单点。
3. 人选择 `practice-three-post` → `ThreePost(robot)` → 建命令、注册两项数值。框架可能在已经启动时创建并调用首次预览，只有停用且预览合格才累计停稳时间。选择后不写参数也能跑。
4. 人启动 → `super.start()` 调度唯一根图 → `schedule(command)`。[整车周期](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/Robot.java#L226) 先 `drive.publishState → planner.readInputs`，再 `Scheduler.run → startFromMeasurement → readFeedback`。只读一次。参数错误不搜索，按原因退出停车。
5. `awaitRoute → followSegment → step`。先查参考、障碍、偏差和超时。过门才调 `deliverGate`，前 15 门核实测方向。未完成且所有检查通过才 `runVelocity`。第 16 门转 `holdAtStop`，终停放行后 `finish → onExit`。三桩不附加机构动作。

[RobotOpMode.end](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/RobotOpMode.java#L23) 只取消根图。切换或停用使运行中的命令失去调度作用域，走 `onExit → onCancel`。`close` 清预览并释放自有数值，不能代替命令停车。新建实例时回到默认值。[框架时序与参数边界](TunableDouble.md#从启动到采用)。

## 两趟谁来串

两项训练都只跑一趟，调度一条命令就够。**如果将来要先走三桩，成功再去地图目标**，策略放在另一个直接继承 `RobotOpMode` 的 Utility 中。只用这个例子说明编排位置，不登记第三项，两趟连跑也未做场地验证。看两个目标的顺序与提前返回即可，读者不必知道有几段轨迹。

```java
@Override
public void start() {
  super.start();
  var sequence = Command.noRequirements(this::runPractice).named("ThreePostThenGoal");
  Scheduler.getDefault().schedule(sequence);
}

private void runPractice(Coroutine coroutine) {
  var goals = List.of(container.threePostGoal(), container.mapGoal());
  for (var goal : goals) {
    var driveToGoal = new PathfindToPose(container.pathfinding(), goal);
    if (!coroutine.await(driveToGoal).successful()) return;
    if (driveToGoal.result() != Result.SUCCESS) return;
  }
}
```

[原双段测试](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/opmode/auto/AutoFactoryTest.java#L175) 已采用这两层判定。`await` 判断子命令是否正常走完调度，`result` 判断业务是否成功。三桩故障会正常返回，但下一趟不能启动。外层协程不持有 Drive，第一趟结束交还，第二趟重新取得并实测起步。它们各有独立的 14 s 预算。这与同一趟内等待电梯、放行后续段共用预算的[三门用例](PathfindToPose.md#把一趟车走完)不同。

## 菜单身份和取消

[菜单 ID 与筛选](TunableDouble.md#回放怎样恢复菜单) 依据完整 ID。切换不能只看 `RobotMode`。运行记录用 `Pathfinding/Source=UTILITY` 和 `Auto/Name=practice-three-post`。Back 的 Source 是 `TELEOP`，驾驶站枚举为 `TELEOPERATED`。

## 以后怎么加

- 新增一条同样执行的练习，在这里增加一个 `@Utility` 入口，目标在任务处生成。有场地限制时同步改 `Robot` 的筛选和菜单验收。单个已知点直接用 `RouteGoal.toPose`。确有独立的几何与解析规则再加同包 `<任务>Goal`。
- [多趟编排](#两趟谁来串)只在发生新顺序和失败策略时写。比赛任务出现时才建 `opmode/auto`，不复用训练菜单名。
- 有独立的资源占用、结束和中断条件才加 Command，例如 [DriveResponse](../../../src/main/java/frc/robot/commands/drive/DriveResponse.java)。给一趟绑定[电梯请求与放行](GateActions.md#交付放行与替换)只需在对应 OpMode 注册动作。没有 `DriveThreePost` 或第二套调度器。
