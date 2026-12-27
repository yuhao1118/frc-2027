// 验证官方搜索的生命周期、每次请求的输入窗口和候选过滤。
// 用标准部署目录在隔离 JVM 启动真实 AD*，其余用例精确控制结果到达的周期。
package frc.robot.pathplanning.planner;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.path.Waypoint;
import frc.robot.Constants.Mode;
import frc.robot.PathfindingAssembly;
import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldDefinition;
import frc.robot.field.NavigationFixture;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.input.RouteGoal.Point;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.planner.RoutePlanner.Ready;
import frc.robot.pathplanning.planner.RoutePlanner.Signal;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.FakeDriveIO;
import java.io.File;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Timer;

class RoutePlannerTest {
  private static final Translation2d START = new Translation2d(15.1, 1.5);
  private static final Translation2d MID = new Translation2d(15.1, 2.7);
  private static final Translation2d GOAL = new Translation2d(15.2, 4);

  private final PathfindingRig rig = new PathfindingRig();
  private final RoutePlanner planner = rig.planner;
  private final RouteGoal destination = RouteGoal.toPose("map", pose(GOAL));

  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void brakingReservesResponseDistanceWithoutCappingCruiseSpeed() {
    double acceleration = planner.config().limits().maxAccelerationMPSSq();
    assertEquals(0, SpeedProfile.stoppingSpeed(0, acceleration), 1e-9);

    double speed = SpeedProfile.stoppingSpeed(.8, acceleration);
    double distance =
        speed * TrajectoryConfig.SETTLE_STABLE_SECONDS + speed * speed / (2 * acceleration);

    assertEquals(.8, distance, 1e-9);
    assertTrue(
        SpeedProfile.stoppingSpeed(5, acceleration) > planner.config().limits().maxVelocityMPS());
  }

  @Test
  void rejectsMoreTurnsThanTheSegmentCanComplete() {
    var stop = new Point(pose(GOAL), true, true, 2, 2, 40);
    var request = RouteGoal.through("spin", FieldAssembly.PRACTICE, List.of(stop));

    planner.start(request, 0, pose(START));
    var zero = new ChassisVelocities();

    assertEquals(Signal.WAITING, planner.poll(pose(START), zero));
    assertEquals(Signal.INVALID_TASK, planner.poll(pose(START), zero));
    assertEquals("INVALID_SECTION_1", planner.rejectionReason());
  }

  @Test
  void explicitStopRebuildsOnlyTheRemainderFromMeasuredPose() {
    var stop = new Point(pose(MID), true, true, 1.25, 1.5);
    var goal = new Point(pose(GOAL), true, true, 2, 2);
    var request = RouteGoal.through("stops", FieldAssembly.PRACTICE, List.of(stop, goal));

    planner.start(request, 0, pose(START));
    var zero = new ChassisVelocities();

    assertEquals(Signal.WAITING, planner.poll(pose(START), zero));
    assertEquals(Signal.WAITING, planner.poll(pose(START), zero));

    var first = assertInstanceOf(Ready.class, planner.poll(pose(START), zero)).segment();

    assertFalse(first.multiTurn());
    assertEquals(stop.pose(), first.poses()[first.poses().length - 1]);
    assertEquals(1, first.gates().size());

    var measured = new Translation2d(15.12, 2.7);
    planner.start(request, 1, pose(measured));

    assertEquals(1, planner.requestId());
    assertEquals(Signal.WAITING, planner.poll(pose(measured), zero));

    var second = assertInstanceOf(Ready.class, planner.poll(pose(measured), zero)).segment();

    assertEquals(pose(measured), second.poses()[0]);
    assertEquals(goal.pose(), second.poses()[second.poses().length - 1]);
    assertEquals(2, second.firstNumber());
    assertEquals(stop.maxSpeed(), second.gates().getFirst().approach().maxVelocityMPS());
    assertEquals(stop.maxAccel(), second.gates().getFirst().approach().maxAccelerationMPSSq());
    assertEquals(0, second.sample(0).speed(), 1e-6);

    // 第二段验证不过，第一段即使正确也不交付。
    var spin = new Point(pose(GOAL), true, true, 2, 2, 40);
    planner.start(
        RouteGoal.through("late", FieldAssembly.PRACTICE, List.of(stop, spin)), 0, pose(START));

    assertEquals(Signal.WAITING, planner.poll(pose(START), zero));
    assertEquals(Signal.WAITING, planner.poll(pose(START), zero));
    assertEquals(Signal.INVALID_TASK, planner.poll(pose(START), zero));
  }

  @Tag("course")
  @Test
  void longestPointListIsPreflightedBeforeMotionAndExtraPointIsRejected() {
    var points = new ArrayList<Point>();

    // 只用一段已知畅通的直线，避免把跨出场地误认成点数限制。
    for (int i = 0; i < 32; i++) {
      points.add(
          new Point(pose(new Translation2d(15.1, 1.5 + .15 * (i + 1))), true, i == 31, 2, 2));
    }

    var request = RouteGoal.through("max", FieldAssembly.PRACTICE, points);
    points.add(new Point(pose(GOAL), true, true, 2, 2));

    assertFalse(RouteGoal.through("extra", FieldAssembly.PRACTICE, points).validFor(planner.map()));
    assertTrue(request.validFor(planner.map()));

    planner.start(request, 0, pose(START));
    var zero = new ChassisVelocities();

    for (int i = 0; i < 32; i++) {
      assertEquals(Signal.WAITING, planner.poll(pose(START), zero));
      assertEquals("", planner.rejectionReason());
    }

    var plan =
        assertInstanceOf(Ready.class, planner.poll(pose(START), zero), planner::rejectionReason)
            .segment();
    assertEquals(request.target(), plan.poses()[plan.poses().length - 1]);
  }

  @Test
  void rejectsWrongLayoutAndLateBlockedPointBeforeStarting() {
    var goal = new Point(pose(GOAL), true, true, 1, 1);
    var blocked = new Point(pose(new Translation2d(8.25, 4)), true, true, 1, 1);

    assertFalse(RouteGoal.through("wrong", "unknown", List.of(goal)).validFor(planner.map()));
    assertFalse(
        RouteGoal.through("blocked", FieldAssembly.PRACTICE, List.of(goal, blocked))
            .validFor(planner.map()));
  }

  private static Pose2d pose(Translation2d translation) {
    return new Pose2d(translation, Rotation2d.ZERO);
  }

  private void reject(String reason, Translation2d current, Translation2d... points) {
    rig.offer(points);
    planner.readInputs();

    assertEquals(Signal.WAITING, planner.poll(pose(current), new ChassisVelocities()));
    assertEquals(reason, planner.rejectionReason());
  }

  @Test
  void noCandidateOrBadGeometryCanNeverBecomeADirectRoute() {
    planner.start(destination, 0, pose(START));
    planner.readInputs();

    assertEquals(Signal.WAITING, planner.poll(pose(START), new ChassisVelocities()));

    reject("EMPTY_PATH", START);
    reject("WRONG_GOAL", START, START, MID, new Translation2d(15.2, 4.002));
    reject("DUPLICATE_POINT", START, START, MID, MID, GOAL);
    reject("BLOCKED_PATH", START, START, new Translation2d(15, Double.NaN), GOAL);
    reject("BLOCKED_PATH", START, START, new Translation2d(17, 2), GOAL);
    reject(
        "BLOCKED_PATH",
        START,
        START,
        new Translation2d(14.7, 2.5),
        new Translation2d(14.9, 2.7),
        GOAL);
    var west = new Translation2d(5, 4);
    planner.start(destination, 0, pose(west));
    reject("BLOCKED_PATH", west, west, new Translation2d(9.8, 4), GOAL);

    assertEquals(2, planner.requestId());
  }

  @Test
  void candidateMustMatchFrozenStartAndCurrentPoseThenLocksOnce() {
    planner.start(destination, 0, pose(START));

    assertEquals(START, rig.start);
    assertEquals(GOAL, rig.goal);

    var far = new Translation2d(15.01, 1.41);
    assertTrue(planner.map().sharesGridCell(START, far));

    reject("WRONG_START", START, far, MID, GOAL);

    assertEquals(2, rig.submitted);
    assertEquals(START, rig.start);
    assertEquals(GOAL, rig.goal);

    reject("WRONG_START", START, far, MID, GOAL);
    reject("WRONG_START", START, GOAL, MID, GOAL);

    assertEquals(2, rig.submitted);
    assertEquals(1, planner.requestId());

    var nearEdge = new Translation2d(15.199, 1.5);
    planner.start(destination, 0, pose(nearEdge));
    reject("WRONG_START", nearEdge, new Translation2d(15.201, 1.5), MID, GOAL);

    assertEquals(3, rig.submitted);

    planner.start(destination, 0, pose(START));
    var drifted = new Translation2d(15.1, 1.551);
    reject("WRONG_START", drifted, far, MID, GOAL);
    reject("START_DRIFT", drifted, START, MID, GOAL);

    assertEquals(4, rig.submitted);

    var now = new Pose2d(15.1, 1.54, Rotation2d.fromDegrees(8));
    rig.offer(
        new Translation2d(15.12, 1.5),
        new Translation2d(15.1, 2.1),
        MID,
        new Translation2d(15.15, 3.4),
        GOAL);
    planner.readInputs();
    var plan =
        assertInstanceOf(
                Ready.class, planner.poll(now, new ChassisVelocities()), planner::rejectionReason)
            .segment();

    assertTrue(plan.duration() > 0);
    assertEquals(now, plan.poses()[0]);
    assertEquals(pose(GOAL), plan.poses()[plan.poses().length - 1]);

    var follower = new GatedTrajectoryFollower(plan, planner.config(), planner.config().gains());
    var first = follower.step(0, now, new ChassisVelocities());

    assertEquals(now, first.reference().pose());

    var end = follower.step(plan.duration(), pose(GOAL), new ChassisVelocities());
    assertEquals(pose(GOAL), end.reference().pose());

    int reads = rig.reads;
    rig.offer(START, MID, GOAL);
    planner.readInputs();

    assertEquals(reads, rig.reads);
    assertEquals(Signal.WAITING, planner.poll(now, new ChassisVelocities()));
  }

  private TrajectorySegment requestedGoal(NavigationGrid map, Translation2d offset) {
    var rig = new PathfindingRig(map);
    var planner = rig.planner;
    var start = START.plus(offset);
    var mid = MID.plus(offset);
    var requested =
        new Pose2d(new Translation2d(15.1, 3.6).plus(offset), Rotation2d.fromDegrees(-45));
    var goal = RouteGoal.toPose("requested", requested);

    assertEquals(Signal.WAITING, planner.start(goal, 0, pose(start)));
    assertEquals(start, rig.start);
    assertEquals(requested.getTranslation(), rig.goal);

    rig.offer(start, mid, GOAL.plus(offset));
    planner.readInputs();

    assertEquals(Signal.WAITING, planner.poll(pose(start), new ChassisVelocities()));
    assertEquals("WRONG_GOAL", planner.rejectionReason());

    rig.offer(
        start,
        new Translation2d(15.1, 1.9).plus(offset),
        mid,
        new Translation2d(15.1, 3.2).plus(offset),
        rig.goal);
    planner.readInputs();
    var result = planner.poll(pose(start), new ChassisVelocities());
    var segment = assertInstanceOf(Ready.class, result).segment();

    assertEquals(requested, segment.sample(segment.duration()).pose());
    assertEquals(1, planner.requestId());
    assertEquals(1, segment.stopNumber());
    assertEquals(start, map.cellCenter(75, 7));
    assertTrue(
        rig.guards.stream()
            .anyMatch(
                hint ->
                    hint.getFirst().equals(new Translation2d(14.9, 2.7).plus(offset))
                        && hint.getFirst().equals(hint.getSecond())));
    assertTrue(
        rig.guards.stream()
            .noneMatch(
                hint ->
                    map.sharesGridCell(hint.getFirst(), start)
                        || map.sharesGridCell(hint.getFirst(), rig.goal)));

    var edge = new Translation2d(15.199, 1.5).plus(offset);
    planner.start(goal, 0, pose(edge));
    rig.offer(new Translation2d(15.201, 1.5).plus(offset), mid, rig.goal);
    planner.readInputs();

    assertEquals(Signal.WAITING, planner.poll(pose(edge), new ChassisVelocities()));
    assertEquals("WRONG_START", planner.rejectionReason());
    assertEquals(2, rig.submitted);

    var west = new Translation2d(5, 4).plus(offset);
    planner.start(RouteGoal.toPose("cross", pose(GOAL.plus(offset))), 0, pose(west));
    rig.offer(west, new Translation2d(9.8, 4).plus(offset), rig.goal);
    planner.readInputs();

    assertEquals(Signal.WAITING, planner.poll(pose(west), new ChassisVelocities()));
    assertEquals("BLOCKED_PATH", planner.rejectionReason());

    return segment;
  }

  @Test
  void searchAndTrajectoryUseTheRequestedGoalInsteadOfTheMapDefault() {
    var base = NavigationFixture.practice();

    // 连同目标一起平移到负坐标区，格子编号不变。若计算依赖零原点，移回后的轨迹就会偏。
    var offset = new Translation2d(-16.125, -3.125);
    var original = requestedGoal(base, Translation2d.ZERO);
    var shifted = requestedGoal(shiftedView(base, offset), offset);

    assertEquals(original.duration(), shifted.duration(), 1e-6);

    for (double fraction : List.of(0.0, 0.5, 1.0)) {
      var a = original.sample(fraction * original.duration());
      var b = shifted.sample(fraction * shifted.duration());
      var restored = b.pose().getTranslation().minus(offset);

      assertEquals(0, a.pose().getTranslation().getDistance(restored), 1e-6);
      assertEquals(0, a.pose().getRotation().minus(b.pose().getRotation()).getRadians(), 1e-6);
      assertEquals(a.vx(), b.vx(), 1e-6);
      assertEquals(a.vy(), b.vy(), 1e-6);
      assertEquals(a.omega(), b.omega(), 1e-6);
    }
  }

  private static NavigationGrid shiftedView(NavigationGrid base, Translation2d offset) {
    return new NavigationGrid() {
      public boolean ready() {
        return base.ready();
      }

      public boolean matches(String name) {
        return base.matches(name);
      }

      public int rows() {
        return base.rows();
      }

      public int columns() {
        return base.columns();
      }

      public Translation2d cellCenter(int x, int y) {
        return base.cellCenter(x, y).plus(offset);
      }

      public boolean sharesGridCell(Translation2d a, Translation2d b) {
        return base.sharesGridCell(a.minus(offset), b.minus(offset));
      }

      public boolean isCellFree(int x, int y) {
        return base.isCellFree(x, y);
      }

      public boolean isCellFree(Translation2d p) {
        return base.isCellFree(p.minus(offset));
      }

      public boolean isSegmentFree(Translation2d a, Translation2d b) {
        return base.isSegmentFree(a.minus(offset), b.minus(offset));
      }
    };
  }

  @Test
  void openBendsAreRoundedWithoutASpeedSpikeBetweenThem() {
    var generator = new TrajectoryGenerator(planner.map(), planner.config());

    // 两个直角弯之间只有 1.2 m，原始点间距 0.2 m。
    var points = new Translation2d[27];

    for (int i = 0; i <= 10; i++) {
      points[i] = new Translation2d(2 + i * .2, 3);
    }

    for (int i = 1; i <= 6; i++) {
      points[10 + i] = new Translation2d(4, 3 + i * .2);
    }

    for (int i = 1; i <= 10; i++) {
      points[16 + i] = new Translation2d(4 + i * .2, 4.2);
    }

    var states =
        generator
            .timeLiveGoal(points, pose(points[0]), new ChassisVelocities(), pose(points[26]))
            .path()
            .getStates();
    var firstTurn = states.get(10).pose.getTranslation();

    assertTrue(firstTurn.getX() < 4 && firstTurn.getY() > 3);

    // 两弯中点仍在行进，速度不应形成一个孤立尖峰。
    double middle = states.get(13).linearVelocity;

    assertTrue(middle > 0);
    assertTrue(middle <= Math.max(states.get(12).linearVelocity, states.get(14).linearVelocity));
  }

  @Test
  void smoothingAcrossABlockedCornerRestoresTheEntireCheckedPath() {
    // 沿禁行区下沿绕到右边。两侧同时取平均会把拐点切回禁行格。
    var start = new Translation2d(13.85, 2.55);
    var approach = new Translation2d(14.35, 2.55);
    var corner = new Translation2d(14.85, 2.55);
    var exit = new Translation2d(14.85, 3.05);
    var candidate = List.of(start, approach, corner, exit, new Translation2d(15.08, 3.48), GOAL);

    assertFalse(planner.map().isCellFree(approach.plus(corner).plus(exit).div(3)));

    planner.start(destination, 0, pose(start));
    rig.offer(candidate.toArray(Translation2d[]::new));
    planner.readInputs();
    var plan =
        assertInstanceOf(
                Ready.class,
                planner.poll(pose(start), new ChassisVelocities()),
                planner::rejectionReason)
            .segment();

    assertEquals(candidate.size(), plan.poses().length);

    for (int i = 0; i < candidate.size(); i++) {
      assertEquals(candidate.get(i), plan.poses()[i].getTranslation());
    }
  }

  @Test
  void cancellationClearsBufferedCandidateAndNoSearchRunsDuringShortMoves() {
    planner.start(destination, 0, pose(START));
    rig.offer(START, MID, GOAL);
    planner.readInputs();
    planner.cancel();

    assertEquals(Signal.WAITING, planner.poll(pose(START), new ChassisVelocities()));

    rig.offer(START, MID, GOAL);
    planner.readInputs();
    var nearby = assertInstanceOf(Ready.class, planner.start(destination, 0, pose(GOAL))).segment();

    assertEquals(0, nearby.duration());

    planner.readInputs();

    assertEquals(1, rig.reads);
    assertEquals(1, rig.submitted);

    var changed = new Translation2d(15.1, 2.1);
    planner.start(destination, 0, pose(changed));
    planner.readInputs();

    assertEquals(Signal.WAITING, planner.poll(pose(changed), new ChassisVelocities()));
    assertEquals("WRONG_START", planner.rejectionReason());

    rig.fail = true;
    planner.readInputs();

    assertEquals(Signal.SEARCH_ERROR, planner.poll(pose(changed), new ChassisVelocities()));

    planner.cancel();
    assertEquals(Signal.WAITING, planner.poll(pose(changed), new ChassisVelocities()));
  }

  @Tag("course")
  @Test
  void narrowCorridorKeepsBothSidesAvailableToThePlanner() {
    var map = NavigationFixture.load(FieldDefinition.forWorld("2026", "").layoutId(), "2026");
    var search = new PathfindingRig(map);

    search.planner.start(
        RouteGoal.toPose("season", map.goal()), 0, pose(new Translation2d(2.25, 4.05)));
    var margins = search.guards.stream().map(pair -> pair.getFirst()).toList();

    for (double y : List.of(1.95, 2.25, 2.55)) {
      var cell = new Translation2d(3.75, y);

      assertTrue(map.isCellFree(cell));
      assertFalse(margins.contains(cell));
    }
  }

  @Test
  void cornerHintsAreReplacedEveryTimeAndNeverBlockEndpoints() {
    var corner = new Translation2d(14.9, 2.7);
    planner.start(destination, 0, pose(START));
    var all = rig.guards;
    var margins = all.stream().map(pair -> pair.getFirst()).toList();

    assertEquals(margins.size(), new HashSet<>(margins).size());
    assertTrue(margins.contains(corner));
    assertTrue(margins.contains(new Translation2d(14.7, 2.5)));
    assertFalse(margins.contains(new Translation2d(14.9, 4.1)));
    assertFalse(margins.contains(new Translation2d(1.1, 3.1)));
    assertFalse(planner.map().isCellFree(new Translation2d(14.7, 2.7)));

    for (var pair : all) {
      assertEquals(pair.getFirst(), pair.getSecond());
      assertTrue(planner.map().isCellFree(pair.getFirst()));
      assertFalse(planner.map().sharesGridCell(pair.getFirst(), GOAL));
    }

    planner.start(destination, 0, pose(corner));

    assertEquals(corner, rig.start);
    assertEquals(all.size() - 1, rig.guards.size());
    assertTrue(
        rig.guards.stream()
            .noneMatch(pair -> planner.map().sharesGridCell(pair.getFirst(), corner)));

    planner.start(destination, 0, pose(START));
    assertEquals(all, rig.guards);
  }

  @Tag("course")
  @Test
  void shortMissingFinalSampleUsesOnlyTheActualLibraryAnchor() {
    var sample = new Translation2d(15.2, 3.994);
    var path =
        PathPlannerPath.fromPathPoints(
            List.of(new PathPoint(START), new PathPoint(MID), new PathPoint(sample)),
            new PathConstraints(2, 2, 3, 6),
            new GoalEndState(0, Rotation2d.ZERO));

    // 缺少锚点或锚点离得太远时，不能拿请求的目标给候选补点。
    assertArrayEquals(new Translation2d[] {START, MID, sample}, GridSearch.coordinates(path));

    path.getWaypoints().add(new Waypoint(null, new Translation2d(15.2, 4.01), null));
    assertEquals(3, GridSearch.coordinates(path).length);

    path.getWaypoints().add(new Waypoint(null, GOAL, null));
    assertArrayEquals(new Translation2d[] {START, MID, sample, GOAL}, GridSearch.coordinates(path));
  }

  @Test
  void officialSearchReadsOnlyTheStagedMapAndLivesForOneProcess(@TempDir Path root)
      throws Exception {
    var file = root.resolve("src/main/deploy/pathplanner/navgrid.json");
    Files.createDirectories(file.getParent());
    var config = root.resolve("fields/field.properties");
    Files.createDirectories(config.getParent());
    Files.writeString(config, "world=practice\n");
    runSearch(root, "missing");

    Files.writeString(file, "{}");
    runSearch(root, "bad");

    Files.write(file, Files.readAllBytes(Path.of("src/main/navigation/practice-v3/navgrid.json")));
    runSearch(root, "practice");
    runSearch(root, "short");
    runSearch(root, "COMBAT_A");
    runSearch(root, "COMBAT_B");

    Files.writeString(config, "world=practice\nrobotCourse=pathfind-short\n");
    runSearch(root, "COMBAT_A-short");
    runSearch(root, "COMBAT_B-short");
  }

  private static void runSearch(Path root, String scenario) throws Exception {
    var output = root.resolve(scenario + ".log");
    var child =
        new ProcessBuilder(
                Path.of(System.getProperty("java.home"), "bin", "java").toString(),
                "-cp",
                root + File.pathSeparator + System.getProperty("java.class.path"),
                "-Djava.library.path=" + System.getProperty("java.library.path"),
                RoutePlannerTest.class.getName(),
                scenario)
            .directory(root.toFile())
            .redirectErrorStream(true)
            .redirectOutput(output.toFile())
            .start();

    if (!child.waitFor(20, TimeUnit.SECONDS)) {
      child.destroyForcibly();
      fail("搜索子进程未结束 " + Files.readString(output));
    }

    assertEquals(0, child.exitValue(), Files.readString(output));
  }

  private static long workers() {
    return Thread.getAllStackTraces().keySet().stream()
        .filter(t -> t.isDaemon() && t.getName().equals("ADStar Planning Thread"))
        .count();
  }

  public static void main(String[] args) throws Exception {
    hal();

    // 用隔离的构建选择与相反的桌面参数，验证两者不会互相覆盖。
    String scenario = args[0];
    boolean shortCourse = scenario.endsWith("short");
    Mode mode = Mode.SIM;

    if (scenario.startsWith("COMBAT")) {
      mode = Mode.valueOf(scenario.split("-")[0]);
    }

    if (mode == Mode.SIM) {
      System.setProperty("frc.field", "practice");

      if (shortCourse) {
        System.setProperty("frc.sim.course", FieldAssembly.SHORT_COURSE);
      }
    } else {
      System.setProperty("frc.field", "2026");

      if (!shortCourse) {
        System.setProperty("frc.sim.course", FieldAssembly.SHORT_COURSE);
      }
    }

    for (int i = 0; i < 2; i++) {
      var state = new PoseState(Timer::getTimestamp);

      try (var layout = FieldAssembly.start(mode);
          var drive =
              new Drive(
                  new FakeDriveIO(),
                  DriveConfig.combatA(),
                  () -> false,
                  Timer::getTimestamp,
                  state)) {
        var grid = FieldAssembly.loadGrid(mode, layout);
        var replay = PathfindingAssembly.createPlanner(Mode.REPLAY, grid, drive);

        assertSame(grid, replay.map());
        assertEquals(i, workers());

        var route = PathfindingAssembly.createPlanner(mode, grid, drive);

        assertSame(grid, route.map());
        assertEquals(0, route.requestId());

        if (scenario.equals("missing") || scenario.equals("bad")) {
          assertFalse(grid.ready());
          assertTrue(grid.error().contains("navgrid.json"));
          assertEquals(0, workers());

          return;
        }

        assertTrue(grid.ready(), grid.error());
        assertEquals(1, workers());
        assertEquals(PathfindingRig.model().limits(), route.config().limits());

        if (shortCourse) {
          assertTrue(grid.matches(FieldAssembly.PRACTICE, FieldAssembly.SHORT_COURSE));
          assertEquals(new Pose2d(9.9, 3.1, Rotation2d.fromDegrees(-45)), grid.goal());

          var start = new Translation2d(6.3, 3.1);
          var formerBoundary = new Translation2d(5.7, 3.1);

          assertTrue(route.map().isSegmentFree(formerBoundary, formerBoundary));
          assertTrue(route.map().isSegmentFree(start, formerBoundary));
          assertFalse(route.map().isSegmentFree(start, new Translation2d(8.25, 3.1)));
          assertFalse(route.map().isSegmentFree(start, grid.goal().getTranslation()));

          // 保留默认起点及两侧偏航起步。其余摆位用于选定短程目标时的验收。
          navigate(route, grid.goal(), new Pose2d(start, Rotation2d.ZERO));
          navigate(route, grid.goal(), new Pose2d(6.1, 3.3, Rotation2d.fromDegrees(10)));
          navigate(route, grid.goal(), new Pose2d(6.5, 2.9, Rotation2d.fromDegrees(-10)));

          assertEquals(1, workers());

          continue;
        }

        // 同一进程内再次按 Back。两个实测起点在同一格，间距超过候选允许的 10 cm。
        var start = new Pose2d(5.00079, 3.99948, Rotation2d.ZERO);

        if (i == 1) {
          start = new Pose2d(5.11639, 3.85910, Rotation2d.ZERO);
        }

        navigate(route, grid.goal(), start);
      }
    }
  }

  private static void navigate(RoutePlanner route, Pose2d goal, Pose2d start)
      throws InterruptedException {
    route.start(RouteGoal.toPose("map", goal), 0, start);
    long timeout = System.nanoTime() + TimeUnit.SECONDS.toNanos(3);

    while (true) {
      route.readInputs();
      var path = route.poll(start, new ChassisVelocities());

      if (path instanceof Ready(var segment)) {
        var poses = segment.poses();

        assertEquals(start, poses[0]);
        assertEquals(goal, poses[poses.length - 1]);
        assertFalse(route.map().isSegmentFree(start.getTranslation(), goal.getTranslation()));

        for (int p = 1; p < poses.length; p++) {
          assertTrue(
              route.map().isSegmentFree(poses[p - 1].getTranslation(), poses[p].getTranslation()));
        }

        break;
      }

      assertEquals(Signal.WAITING, path);
      assertTrue(System.nanoTime() < timeout, () -> start + " " + route.rejectionReason());

      Thread.sleep(10);
    }

    route.cancel();
  }
}
