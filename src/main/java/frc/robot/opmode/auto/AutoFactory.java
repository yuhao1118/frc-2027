// 自动命令工厂：按名构造自动命令并预览轨迹，缓存 Choreo 轨迹。
// 联盟来自容器统一入口（框架 MatchState）；Hold 锁轮，其余为轨迹跟随，未知名称停车。
package frc.robot.opmode.auto;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.commands.drive.FollowTrajectory;
import frc.robot.commands.drive.FollowTrajectory.Reason;
import frc.robot.commands.drive.PathfindToPose;
import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldTransforms;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tuning;
import frc.robot.pathplanning.RoutePlanner;
import frc.robot.pathplanning.RoutePlanner.Request;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.pathplanning.pathloader.ChoreoPathLoader;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;

/** 自动装配：预热轨迹缓存，按名取命令与预览；联盟与时钟由调用方注入。 */
public final class AutoFactory {
  private static final List<String> ROUTES = List.of("straight", "arc", "back");

  record Route(Optional<Trajectory<SwerveSample>> path, Tuning limits, boolean blueOnly) {}

  private final Map<String, Route> routes;
  private final Drive drive;
  private final PoseState poseState;
  private final Supplier<Optional<Alliance>> alliance;
  private final DoubleSupplier clock;
  private final RoutePlanner planner;
  private Request threePost;

  public AutoFactory(
      Drive drive,
      PoseState poseState,
      Supplier<Optional<Alliance>> alliance,
      DoubleSupplier clock,
      FieldAssembly layout,
      RoutePlanner planner) {
    this(drive, poseState, alliance, clock, planner, loadRoutes(layout, Constants.MODE));
    if (planner != null && planner.map().practice()) {
      threePost =
          loadTask(
              new ChoreoPathLoader(),
              PracticeRoutes.THREE_POST,
              layout.layoutId(),
              Constants.MODE,
              true);
    }
  }

  AutoFactory(
      Drive drive,
      PoseState poseState,
      Supplier<Optional<Alliance>> alliance,
      DoubleSupplier clock,
      RoutePlanner planner,
      Map<String, Route> routes) {
    this.planner = planner;
    this.routes = Map.copyOf(routes);
    this.drive = drive;
    this.poseState = poseState;
    this.alliance = alliance;
    this.clock = clock;
  }

  static Map<String, Route> loadRoutes(FieldAssembly layout, Mode mode) {
    var repository = new ChoreoPathLoader();
    var loaded = new HashMap<String, Route>();
    boolean examples = true;
    if (layout.legacyPractice()) {
      var prior = PracticeRoutes.Legacy.read();
      examples = prior.includesExamples();
      addPractice(repository, loaded, prior.routes());
    } else if (layout.field().getName().equals(FieldAssembly.PRACTICE)) {
      examples = mode == Mode.SIM || mode == Mode.REPLAY;
      addPractice(repository, loaded, PracticeRoutes.STANDARD);
      if (examples) addPractice(repository, loaded, PracticeRoutes.OPEN);
    }
    if (examples) {
      for (var name : ROUTES)
        loaded.put(
            name, new Route(repository.load(name), TrajectoryConstants.followerTuning(), false));
    }
    return Map.copyOf(loaded);
  }

  private static void addPractice(
      ChoreoPathLoader repository, Map<String, Route> loaded, List<PracticeRoutes.Route> practice) {
    for (var entry : practice) {
      var path = repository.load(entry.file()).filter(t -> t.name().equals(entry.file()));
      loaded.put(entry.menu(), new Route(path, entry.limits(), true));
    }
  }

  /** 动态目标单独预览和调度，不进入 Choreo 文件表，也不走首段的位姿重置。 */
  static Request loadTask(
      ChoreoPathLoader loader, String name, String layout, Mode mode, boolean local) {
    return new Request(name, layout, loader.loadWaypoints(name, mode), local);
  }

  public PathfindToPose pathfind(Request request) {
    return new PathfindToPose(drive, poseState, alliance, clock, planner, null, request);
  }

  PathfindToPose threePost() {
    if (threePost == null)
      return pathfind(new Request(PracticeRoutes.THREE_POST, "", List.of(), true));
    return pathfind(threePost);
  }

  PathfindToPose pathfind() {
    return new PathfindToPose(drive, poseState, alliance, clock, planner);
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
    var route = routes.get(name);
    if (route == null) {
      rejectPreview(name);
      return FollowTrajectory.unknownRoute(drive, poseState, name, clock);
    }
    Supplier<Optional<Alliance>> allowed = side;
    if (route.blueOnly()) allowed = () -> practiceAlliance(name, side.get());
    if (route.path().isEmpty()) rejectPreview(name);
    return new FollowTrajectory(
        drive, poseState, name, route::path, allowed, first, clock, route.limits());
  }

  // 练习车若按红方旋转路线会撞上实体障碍。和未知联盟共用跟随器的停车出口。
  private Optional<Alliance> practiceAlliance(String name, Optional<Alliance> side) {
    Logger.recordOutput("Auto/RedRejected", side.orElse(null) == Alliance.RED);
    if (side.orElse(null) == Alliance.BLUE) return side;
    rejectPreview(name);
    return Optional.empty();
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
    var route = routes.get(name);
    var known = alliance.get();
    if (route == null
        || route.path().isEmpty()
        || (route.blueOnly() && known.orElse(null) != Alliance.BLUE)) {
      rejectPreview(name);
      return;
    }
    var trajectory = route.path().orElseThrow();
    Logger.recordOutput("Auto/PreviewRejected", "");
    Logger.recordOutput("Auto/TrajectoryName", trajectory.name());
    Logger.recordOutput("Auto/Duration", trajectory.getTotalTime());
    Logger.recordOutput("Auto/Gates", trajectory.events().size());
    // 赛季样例在联盟未知时仍可预览蓝方原轨迹。
    boolean red = known.isPresent() && known.get() == Alliance.RED;
    Logger.recordOutput("Auto/Trajectory", FieldTransforms.forAlliance(trajectory, red).getPoses());
    Logger.recordOutput("Auto/Name", name);
  }
}
