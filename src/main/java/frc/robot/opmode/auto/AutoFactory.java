// 自动命令工厂：按名构造自动命令并预览轨迹，缓存 Choreo 轨迹。
// 联盟来自容器统一入口（框架 MatchState）；Hold 锁轮，其余为轨迹跟随，未知名称停车。
package frc.robot.opmode.auto;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.commands.drive.FollowTrajectory;
import frc.robot.commands.drive.FollowTrajectory.Reason;
import frc.robot.field.FieldTransforms;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tuning;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.pathplanning.TrajectoryRepository;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import java.util.stream.Collectors;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;

/** 自动装配：预热轨迹缓存，按名取命令与预览；联盟与时钟由调用方注入。 */
public final class AutoFactory {
  private static final List<String> ROUTES = List.of("straight", "arc", "back");

  private final Map<String, Optional<Trajectory<SwerveSample>>> routes;
  private final Drive drive;
  private final PoseState poseState;
  private final Supplier<Optional<Alliance>> alliance;
  private final DoubleSupplier clock;
  private final Tuning tuning;

  /** 由装配入口选定一份路线表，容器只传入同一组底盘、状态、联盟和时钟。 */
  @FunctionalInterface
  public interface Builder {
    AutoFactory create(
        Drive drive, PoseState pose, Supplier<Optional<Alliance>> alliance, DoubleSupplier clock);
  }

  public AutoFactory(
      Drive drive,
      PoseState poseState,
      Supplier<Optional<Alliance>> alliance,
      DoubleSupplier clock) {
    this(drive, poseState, alliance, clock, loadRoutes());
  }

  static Map<String, Optional<Trajectory<SwerveSample>>> loadRoutes() {
    var repository = new TrajectoryRepository();
    return ROUTES.stream().collect(Collectors.toUnmodifiableMap(name -> name, repository::load));
  }

  AutoFactory(
      Drive drive,
      PoseState poseState,
      Supplier<Optional<Alliance>> alliance,
      DoubleSupplier clock,
      Map<String, Optional<Trajectory<SwerveSample>>> routes) {
    this(drive, poseState, alliance, clock, routes, TrajectoryConstants.followerTuning());
  }

  AutoFactory(
      Drive drive,
      PoseState poseState,
      Supplier<Optional<Alliance>> alliance,
      DoubleSupplier clock,
      Map<String, Optional<Trajectory<SwerveSample>>> routes,
      Tuning tuning) {
    this.tuning = tuning;
    this.routes = Map.copyOf(routes);
    this.drive = drive;
    this.poseState = poseState;
    this.alliance = alliance;
    this.clock = clock;
  }

  /** 供 OpMode 与测试按名取自动命令；Hold 锁轮，其余为轨迹跟随，未知名称停车。 */
  public Command command(String name) {
    if (name.equals("Hold")) {
      return drive
          .run(
              coroutine -> {
                recordHold();
                while (true) {
                  drive.stopWithX();
                  coroutine.yield();
                }
              })
          .whenExited(drive::stop)
          .named("LockWheels");
    }
    return segment(name, alliance, true);
  }

  /** 多段出发前检查所有名字。遇到 Hold 或未登记的名字，返回只停车并记原因的命令。 */
  Optional<Command> rejectUnknown(String... names) {
    for (String name : names) {
      if (!routes.containsKey(name)) {
        return Optional.of(FollowTrajectory.unknownRoute(drive, poseState, name, clock));
      }
    }
    return Optional.empty();
  }

  /** 整条路线在开始时读取一次联盟。只有首段能重置位姿。 */
  public FollowTrajectory first(String name, Optional<Alliance> side) {
    return segment(name, () -> side, true);
  }

  /** 续段使用同一联盟，核对上一段终点和当前实测位姿。 */
  public FollowTrajectory next(String name, Optional<Alliance> side, Pose2d previousEnd) {
    return segment(name, () -> side, false).afterStopAt(previousEnd);
  }

  private FollowTrajectory segment(String name, Supplier<Optional<Alliance>> side, boolean first) {
    if (!routes.containsKey(name)) {
      return FollowTrajectory.unknownRoute(drive, poseState, name, clock);
    }
    return new FollowTrajectory(
        drive, poseState, name, () -> routes.get(name), side, first, clock, tuning);
  }

  private void recordHold() {
    Logger.recordOutput("Auto/Name", "Hold");
    Logger.recordOutput("Auto/Phase", 0.0);
    Logger.recordOutput("Auto/GateIndex", 0);
    Logger.recordOutput("Auto/Result", "HOLD");
    Logger.recordOutput("Auto/Reason", Reason.NONE.name());
  }

  void rejectPreview(String name) {
    Logger.recordOutput("Auto/Trajectory", new Pose2d[0]);
    Logger.recordOutput("Auto/TrajectoryName", "");
    Logger.recordOutput("Auto/Duration", 0.);
    Logger.recordOutput("Auto/Gates", 0);
    Logger.recordOutput("Auto/PreviewRejected", name);
  }

  /** 选中路线时在 disabled 周期预览轨迹位姿与名称，供 AdvantageScope 提前查看。 */
  public void preview(String name) {
    var trajectory = routes.getOrDefault(name, Optional.empty()).orElse(null);
    if (trajectory == null) {
      rejectPreview(name);
      return;
    }
    Logger.recordOutput("Auto/PreviewRejected", "");
    Logger.recordOutput("Auto/TrajectoryName", trajectory.name());
    Logger.recordOutput("Auto/Duration", trajectory.getTotalTime());
    Logger.recordOutput("Auto/Gates", trajectory.events().size());
    // 预览与运行用同一个换边；联盟未知时显示蓝方原轨迹。
    var known = alliance.get();
    boolean red = known.isPresent() && known.get() == Alliance.RED;
    Logger.recordOutput("Auto/Trajectory", FieldTransforms.forAlliance(trajectory, red).getPoses());
    Logger.recordOutput("Auto/Name", name);
  }
}
