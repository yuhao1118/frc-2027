// 验证官方搜索的生命周期、每次请求的输入窗口和候选过滤。
// 用标准部署目录在隔离 JVM 启动真实 AD*，其余用例精确控制结果到达的周期。
package frc.robot.pathplanning;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.path.Waypoint;
import frc.robot.Constants.Mode;
import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldDefinition;
import frc.robot.field.NavigationFixture;
import frc.robot.opmode.auto.PracticeRoutes;
import frc.robot.pathplanning.RoutePlanner.Point;
import frc.robot.pathplanning.RoutePlanner.Request;
import frc.robot.pathplanning.pathloader.ChoreoPathLoader;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.FakeDriveIO;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.BeforeAll;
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

  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void brakingReservesResponseDistanceWithoutCappingCruiseSpeed() {
    double acceleration = planner.limits().maxAccelerationMPSSq();
    assertEquals(0, RouteTrajectoryGenerator.stoppingSpeed(0, acceleration), 1e-9);
    double speed = RouteTrajectoryGenerator.stoppingSpeed(.8, acceleration);
    double distance =
        speed * TrajectoryConstants.SETTLE_STABLE_SECONDS + speed * speed / (2 * acceleration);
    assertEquals(.8, distance, 1e-9);
    assertTrue(
        RouteTrajectoryGenerator.stoppingSpeed(5, acceleration)
            > planner.limits().maxVelocityMPS());
  }

  @Test
  void fixedAndEditedPathsCacheSeparatelyInEitherOrder() {
    for (boolean fixedFirst : List.of(false, true)) {
      var loader = new ChoreoPathLoader();
      if (fixedFirst) loader.load("straight").orElseThrow();
      var points = loader.loadWaypoints("straight", Mode.SIM);
      assertEquals(2, points.size());
      assertEquals(1.5, points.getFirst().maxSpeed());
      var path = loader.load("straight").orElseThrow();
      assertTrue(path.getTotalTime() > 0);
      assertSame(points, loader.loadWaypoints("straight", Mode.SIM));
      assertSame(path, loader.load("straight").orElseThrow());
    }
  }

  @Test
  void rejectsMoreTurnsThanTheSegmentCanComplete() {
    var stop = new Point(pose(GOAL), true, true, 2, 2, 40);
    var request = new Request("spin", FieldAssembly.PRACTICE, List.of(stop));
    planner.startSegmentGoal(request, 0, START);
    var zero = new ChassisVelocities();
    assertTrue(planner.pollPlan(pose(START), zero).isEmpty());
    assertTrue(planner.pollPlan(pose(START), zero).isEmpty());
    assertTrue(planner.segmentFailed());
    assertEquals("INVALID_SECTION_1", planner.rejectionReason());
  }

  @Test
  void explicitStopRebuildsOnlyTheRemainderFromMeasuredPose() {
    var stop = new Point(pose(MID), true, true, 2, 2);
    var goal = new Point(pose(GOAL), true, true, 2, 2);
    var request = new Request("stops", FieldAssembly.PRACTICE, List.of(stop, goal));
    planner.startSegmentGoal(request, 0, START);
    var zero = new ChassisVelocities();
    assertTrue(planner.pollPlan(pose(START), zero).isEmpty());
    assertTrue(planner.pollPlan(pose(START), zero).isEmpty());
    var first = planner.pollPlan(pose(START), zero).orElseThrow();
    assertFalse(first.multiTurn());
    assertEquals(stop.pose(), first.poses()[first.poses().length - 1]);
    assertEquals(1, first.crossingDirections().size());
    var measured = new Translation2d(15.12, 2.7);
    planner.startSegmentGoal(request, 1, measured);
    assertEquals(1, planner.requestId());
    assertTrue(planner.pollPlan(pose(measured), zero).isEmpty());
    var second = planner.pollPlan(pose(measured), zero).orElseThrow();
    assertEquals(pose(measured), second.poses()[0]);
    assertEquals(goal.pose(), second.poses()[second.poses().length - 1]);
  }

  @Test
  void longestPointListIsPreflightedBeforeMotionAndExtraPointIsRejected() {
    var points = new ArrayList<Point>();
    // 只用一段已知畅通的直线，避免把跨出场地误认成点数限制。
    for (int i = 0; i < 32; i++) {
      points.add(
          new Point(pose(new Translation2d(15.1, 1.5 + .15 * (i + 1))), true, i == 31, 2, 2));
    }
    var request = new Request("max", FieldAssembly.PRACTICE, points);
    points.add(new Point(pose(GOAL), true, true, 2, 2));
    assertFalse(planner.isValidRequest(new Request("extra", FieldAssembly.PRACTICE, points)));
    assertTrue(planner.isValidRequest(request));
    planner.startSegmentGoal(request, 0, START);
    var zero = new ChassisVelocities();
    for (int i = 0; i < 32; i++) {
      assertTrue(planner.pollPlan(pose(START), zero).isEmpty());
      assertEquals("", planner.rejectionReason());
    }
    var plan =
        planner
            .pollPlan(pose(START), zero)
            .orElseThrow(() -> new AssertionError(planner.rejectionReason()));
    assertEquals(request.goal(), plan.poses()[plan.poses().length - 1]);
  }

  @Test
  void threePostPlansFromMeasuredStartAndKeepsAllGates() {
    var points = new ChoreoPathLoader().loadWaypoints("practice-three-post", Mode.SIM);
    var request = PracticeRoutes.threePost(planner.map(), points);
    assertTrue(planner.isValidRequest(request));
    var start = new Pose2d(1.2, 4, Rotation2d.ZERO);
    planner.startSegmentGoal(request, 0, start.getTranslation());
    for (int i = 0; i < points.size(); i++) {
      assertTrue(planner.pollPlan(start, new ChassisVelocities()).isEmpty());
      assertEquals("", planner.rejectionReason());
    }
    var plan =
        planner
            .pollPlan(start, new ChassisVelocities())
            .orElseThrow(() -> new AssertionError(planner.rejectionReason()));
    assertEquals(start, plan.poses()[0]);
    assertEquals(request.goal(), plan.poses()[plan.poses().length - 1]);
    int gate = 0;
    for (var sample : plan.poses()) {
      if (gate < points.size()
          && sample.getTranslation().getDistance(points.get(gate).pose().getTranslation()) < .001)
        gate++;
    }
    assertEquals(16, gate);
    // 清理规划草稿后，已交付的各门方向仍由本段持有。
    planner.cancel();
    var unrelated = new Request("other", FieldAssembly.PRACTICE, points);
    assertFalse(plan.crossingGateForward(unrelated, 0, new ChassisVelocities(0, 1, 0)));
    double[] tangents = {90, 0, -84, 0, 96, 180, -96, 180, 90, 0, -84, 0, 84, 0, -90, 180};
    for (int i = 0; i < tangents.length; i++) {
      var direction = Rotation2d.fromDegrees(tangents[i]);
      assertTrue(
          plan.crossingGateForward(
              request, i, new ChassisVelocities(direction.getCos(), direction.getSin(), 0)));
      assertFalse(
          plan.crossingGateForward(
              request, i, new ChassisVelocities(-direction.getCos(), -direction.getSin(), 0)));
    }
    assertTrue(plan.multiTurn());
    assertTrue(plan.duration() < 14);
    var a = new Translation2d(1.1, 5);
    var b = new Translation2d(3, 5);
    assertTrue(planner.canTraverse(null, a, b));
    assertFalse(planner.canTraverse(request, a, b));
  }

  @Test
  void threePostSearchExclusionsDoNotCarryOverToTheNextGoal() {
    var points = new ChoreoPathLoader().loadWaypoints("practice-three-post", Mode.SIM);
    var request = PracticeRoutes.threePost(planner.map(), points);
    var start = new Translation2d(3, 5);
    var post = new Translation2d(2, 5);
    assertTrue(planner.map().isCellFree(post));
    // 从第一根桩的另一侧起步，让首段无法直连，检查真正提交给搜索器的排除格。
    planner.startSegmentGoal(request, 0, start);
    assertTrue(planner.pollPlan(pose(start), new ChassisVelocities()).isEmpty());
    assertEquals(1, rig.submitted);
    assertTrue(rig.guards.stream().anyMatch(cell -> cell.getFirst().getDistance(post) < .2));
    rig.offer(start, post, rig.goal);
    planner.readInputs();
    assertTrue(planner.pollPlan(pose(start), new ChassisVelocities()).isEmpty());
    assertEquals("BLOCKED_PATH", planner.rejectionReason());

    planner.startLiveGoal(start, planner.map().goal());
    assertEquals(2, rig.submitted);
    assertTrue(rig.guards.stream().noneMatch(cell -> cell.getFirst().getDistance(post) < .2));
    assertTrue(planner.canTraverse(null, start, post));
  }

  @Test
  void rejectsWrongLayoutAndLateBlockedPointBeforeStarting() {
    var goal = new Point(pose(GOAL), true, true, 1, 1);
    var blocked = new Point(pose(new Translation2d(8.25, 4)), true, true, 1, 1);
    assertFalse(planner.isValidRequest(new Request("wrong", "unknown", List.of(goal))));
    assertFalse(
        planner.isValidRequest(
            new Request("blocked", FieldAssembly.PRACTICE, List.of(goal, blocked))));
  }

  private static Pose2d pose(Translation2d translation) {
    return new Pose2d(translation, Rotation2d.ZERO);
  }

  private void reject(String reason, Translation2d current, Translation2d... points) {
    rig.offer(points);
    planner.readInputs();
    assertFalse(planner.searchFailed());
    assertTrue(planner.pollPlan(pose(current), new ChassisVelocities()).isEmpty());
    assertEquals(reason, planner.rejectionReason());
  }

  @Test
  void noCandidateOrBadGeometryCanNeverBecomeADirectRoute() {
    planner.startLiveGoal(START, planner.map().goal());
    planner.readInputs();
    assertTrue(planner.pollPlan(pose(START), new ChassisVelocities()).isEmpty());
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
    planner.startLiveGoal(west, planner.map().goal());
    reject("BLOCKED_PATH", west, west, new Translation2d(9.8, 4), GOAL);
    assertEquals(2, planner.requestId());
  }

  @Test
  void candidateMustMatchFrozenStartAndCurrentPoseThenLocksOnce() {
    planner.startLiveGoal(START, planner.map().goal());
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
    planner.startLiveGoal(nearEdge, planner.map().goal());
    reject("WRONG_START", nearEdge, new Translation2d(15.201, 1.5), MID, GOAL);
    assertEquals(3, rig.submitted);
    planner.startLiveGoal(START, planner.map().goal());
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
        planner
            .pollPlan(now, new ChassisVelocities())
            .orElseThrow(() -> new AssertionError(planner.rejectionReason()));
    assertTrue(plan.duration() > 0);
    assertEquals(now, plan.poses()[0]);
    assertEquals(pose(GOAL), plan.poses()[plan.poses().length - 1]);
    var first = plan.follower().step(0, now, new ChassisVelocities());
    assertEquals(now, first.target());
    var end = plan.follower().step(plan.duration(), pose(GOAL), new ChassisVelocities());
    assertEquals(pose(GOAL), end.target());
    int reads = rig.reads;
    rig.offer(START, MID, GOAL);
    planner.readInputs();
    assertEquals(reads, rig.reads);
    assertTrue(planner.pollPlan(now, new ChassisVelocities()).isEmpty());
  }

  @Test
  void searchAndTrajectoryUseTheRequestedGoalInsteadOfTheMapDefault() {
    var requested = new Pose2d(15.1, 3.6, Rotation2d.fromDegrees(-45));
    assertNotEquals(planner.map().goal(), requested);
    planner.startLiveGoal(START, requested);
    assertEquals(requested.getTranslation(), rig.goal);
    reject("WRONG_GOAL", START, START, MID, GOAL);

    rig.offer(START, new Translation2d(15.1, 1.9), MID, new Translation2d(15.1, 3.2), rig.goal);
    planner.readInputs();
    var plan =
        planner
            .pollPlan(pose(START), new ChassisVelocities())
            .orElseThrow(() -> new AssertionError(planner.rejectionReason()));
    assertEquals(requested, plan.poses()[plan.poses().length - 1]);
  }

  @Test
  void openBendsAreRoundedWithoutASpeedSpikeBetweenThem() {
    var drive = DriveConfig.combatA().drive();
    var generator =
        new RouteTrajectoryGenerator(
            Drive.robotConfig(drive), planner.limits(), drive.maxSteerRate());
    // 两个直角弯之间只有 1.2 m，原始点间距 0.2 m。
    var points = new Translation2d[27];
    for (int i = 0; i <= 10; i++) points[i] = new Translation2d(2 + i * .2, 3);
    for (int i = 1; i <= 6; i++) points[10 + i] = new Translation2d(4, 3 + i * .2);
    for (int i = 1; i <= 10; i++) points[16 + i] = new Translation2d(4 + i * .2, 4.2);

    var states =
        generator
            .generateLiveTrajectory(
                points, pose(points[0]), new ChassisVelocities(), pose(points[26]), planner.map())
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

    planner.startLiveGoal(start, planner.map().goal());
    rig.offer(candidate.toArray(Translation2d[]::new));
    planner.readInputs();
    var plan =
        planner
            .pollPlan(pose(start), new ChassisVelocities())
            .orElseThrow(() -> new AssertionError(planner.rejectionReason()));
    assertEquals(candidate.size(), plan.poses().length);
    for (int i = 0; i < candidate.size(); i++) {
      assertEquals(candidate.get(i), plan.poses()[i].getTranslation());
    }
  }

  @Test
  void cancellationClearsBufferedCandidateAndNoSearchRunsDuringShortMoves() {
    planner.startLiveGoal(START, planner.map().goal());
    rig.offer(START, MID, GOAL);
    planner.readInputs();
    planner.cancel();
    assertTrue(planner.pollPlan(pose(START), new ChassisVelocities()).isEmpty());
    rig.offer(START, MID, GOAL);
    planner.readInputs();
    var nearby = planner.startNearbyGoal(pose(GOAL), planner.map().goal());
    assertEquals(0, nearby.duration());
    planner.readInputs();
    assertEquals(1, rig.reads);
    assertEquals(1, rig.submitted);
    var changed = new Translation2d(15.1, 2.1);
    planner.startLiveGoal(changed, planner.map().goal());
    planner.readInputs();
    assertTrue(planner.pollPlan(pose(changed), new ChassisVelocities()).isEmpty());
    assertEquals("WRONG_START", planner.rejectionReason());
    rig.fail = true;
    planner.readInputs();
    assertTrue(planner.searchFailed());
    planner.cancel();
    assertFalse(planner.searchFailed());
  }

  @Test
  void narrowCorridorKeepsBothSidesAvailableToThePlanner() {
    var map = NavigationFixture.load(FieldDefinition.forWorld("2026", "").layoutId(), "2026");
    var search = new PathfindingRig(map);
    search.planner.startLiveGoal(new Translation2d(2.25, 4.05), search.planner.map().goal());
    var margins = search.guards.stream().map(pair -> pair.getFirst()).toList();
    for (double y : List.of(1.95, 2.25, 2.55)) {
      var cell = new Translation2d(3.75, y);
      assertTrue(map.isCellFree(cell));
      assertFalse(margins.contains(cell));
    }
  }

  @Test
  void cornerHintsNeverReplaceTheOriginalMap() {
    var map = planner.map();
    planner.startLiveGoal(START, planner.map().goal());
    var margins = rig.guards.stream().map(pair -> pair.getFirst()).toList();
    assertEquals(margins.size(), new HashSet<>(margins).size());
    assertTrue(margins.stream().allMatch(map::isCellFree));
    assertTrue(margins.contains(new Translation2d(14.9, 2.7)));
    assertTrue(margins.contains(new Translation2d(14.7, 2.5)));
    assertFalse(margins.contains(new Translation2d(14.9, 4.1)));
    assertFalse(margins.contains(new Translation2d(1.1, 3.1)));
    assertFalse(map.isCellFree(new Translation2d(14.7, 2.7)));
  }

  @Test
  void cornerHintsAreReplacedEveryTimeAndNeverBlockEndpoints() {
    var corner = new Translation2d(14.9, 2.7);
    planner.startLiveGoal(START, planner.map().goal());
    var all = rig.guards;
    assertFalse(all.isEmpty());
    assertTrue(all.stream().anyMatch(pair -> pair.getFirst().equals(corner)));
    for (var pair : all) {
      assertEquals(pair.getFirst(), pair.getSecond());
      assertTrue(planner.map().isCellFree(pair.getFirst()));
      assertFalse(planner.map().sharesGridCell(pair.getFirst(), GOAL));
    }
    planner.startLiveGoal(corner, planner.map().goal());
    assertEquals(corner, rig.start);
    assertEquals(all.size() - 1, rig.guards.size());
    assertTrue(
        rig.guards.stream()
            .noneMatch(pair -> planner.map().sharesGridCell(pair.getFirst(), corner)));
    planner.startLiveGoal(START, planner.map().goal());
    assertEquals(all, rig.guards);
  }

  @Test
  void shortMissingFinalSampleUsesOnlyTheActualLibraryAnchor() {
    var sample = new Translation2d(15.2, 3.994);
    var path =
        PathPlannerPath.fromPathPoints(
            List.of(new PathPoint(START), new PathPoint(MID), new PathPoint(sample)),
            new PathConstraints(2, 2, 3, 6),
            new GoalEndState(0, Rotation2d.ZERO));
    // 缺少锚点或锚点离得太远时，不能拿请求的目标给候选补点。
    assertArrayEquals(new Translation2d[] {START, MID, sample}, RoutePlanner.coordinates(path));
    path.getWaypoints().add(new Waypoint(null, new Translation2d(15.2, 4.01), null));
    assertEquals(3, RoutePlanner.coordinates(path).length);
    path.getWaypoints().add(new Waypoint(null, GOAL, null));
    assertArrayEquals(
        new Translation2d[] {START, MID, sample, GOAL}, RoutePlanner.coordinates(path));
  }

  @Test
  void officialSearchReadsOnlyTheStagedMapAndLivesForOneProcess(@TempDir Path root)
      throws Exception {
    var file = root.resolve("src/main/deploy/pathplanner/navgrid.json");
    Files.createDirectories(file.getParent());
    runSearch(root, "missing");
    Files.writeString(file, "{}");
    runSearch(root, "bad");
    Files.write(file, Files.readAllBytes(Path.of("src/main/navigation/practice-v3/navgrid.json")));
    runSearch(root, "practice");
    runSearch(root, "short");
  }

  private static void runSearch(Path root, String scenario) throws Exception {
    var output = root.resolve(scenario + ".log");
    var child =
        new ProcessBuilder(
                Path.of(System.getProperty("java.home"), "bin", "java").toString(),
                "-cp",
                System.getProperty("java.class.path"),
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
    // 子进程的部署目录只摆了训练场图，不受当次实车构建选图影响。
    System.setProperty("frc.field", "practice");
    boolean shortCourse = args[0].equals("short");
    if (shortCourse) System.setProperty("frc.sim.course", FieldAssembly.SHORT_COURSE);
    for (int i = 0; i < 2; i++) {
      var state = new PoseState(Timer::getTimestamp);
      try (var layout = FieldAssembly.start(Mode.SIM);
          var drive =
              new Drive(
                  new FakeDriveIO(),
                  DriveConfig.combatA(),
                  () -> false,
                  Timer::getTimestamp,
                  state)) {
        for (var mode : List.of(Mode.COMBAT_A, Mode.COMBAT_B, Mode.REPLAY)) {
          assertFalse(RoutePlanner.create(mode, layout, drive).map().ready());
        }
        assertEquals(i, workers());
        var route = RoutePlanner.create(Mode.SIM, layout, drive);
        assertEquals(0, route.requestId());
        if (!shortCourse && !args[0].equals("practice")) {
          assertFalse(route.map().ready());
          assertTrue(route.map().error().contains("navgrid.json"));
          assertEquals(0, workers());
          return;
        }
        assertTrue(route.map().ready(), route.map().error());
        assertEquals(1, workers());
        var model = drive.driveModel();
        var limits = TrajectoryConstants.navigationLimits(model, Drive.robotConfig(model));
        assertEquals(limits.maxVelocityMPS(), route.limits().maxVelocityMPS());
        assertEquals(limits.maxAccelerationMPSSq(), route.limits().maxAccelerationMPSSq());
        assertEquals(
            limits.maxAngularVelocityRadPerSec(), route.limits().maxAngularVelocityRadPerSec());
        assertEquals(
            limits.maxAngularAccelerationRadPerSecSq(),
            route.limits().maxAngularAccelerationRadPerSecSq());
        if (shortCourse) {
          assertTrue(route.map().matches(FieldAssembly.PRACTICE, FieldAssembly.SHORT_COURSE));
          assertEquals(new Pose2d(9.9, 3.1, Rotation2d.fromDegrees(-45)), route.map().goal());
          var start = new Translation2d(6.3, 3.1);
          var formerBoundary = new Translation2d(5.7, 3.1);
          assertTrue(route.canTraverse(null, formerBoundary, formerBoundary));
          assertTrue(route.canTraverse(null, start, formerBoundary));
          assertFalse(route.canTraverse(null, start, new Translation2d(8.25, 3.1)));
          assertFalse(route.canTraverse(null, start, route.map().goal().getTranslation()));
          // 保留默认起点及两侧偏航起步。其余摆位用于选定短程目标时的验收。
          navigate(route, new Pose2d(start, Rotation2d.ZERO));
          navigate(route, new Pose2d(6.1, 3.3, Rotation2d.fromDegrees(10)));
          navigate(route, new Pose2d(6.5, 2.9, Rotation2d.fromDegrees(-10)));
          assertEquals(1, workers());
          return;
        }
        // 同一进程内再次按 Back。两个实测起点在同一格，间距超过候选允许的 10 cm。
        var start = new Pose2d(5.00079, 3.99948, Rotation2d.ZERO);
        if (i == 1) start = new Pose2d(5.11639, 3.85910, Rotation2d.ZERO);
        navigate(route, start);
      }
    }
  }

  private static void navigate(RoutePlanner route, Pose2d start) throws InterruptedException {
    route.startLiveGoal(start.getTranslation(), route.map().goal());
    long timeout = System.nanoTime() + TimeUnit.SECONDS.toNanos(3);
    while (true) {
      route.readInputs();
      var path = route.pollPlan(start, new ChassisVelocities());
      if (path.isPresent()) {
        var poses = path.get().poses();
        assertEquals(start, poses[0]);
        assertEquals(route.map().goal(), poses[poses.length - 1]);
        assertFalse(
            route.map().isSegmentFree(start.getTranslation(), route.map().goal().getTranslation()));
        for (int p = 1; p < poses.length; p++) {
          assertTrue(
              route.canTraverse(null, poses[p - 1].getTranslation(), poses[p].getTranslation()));
        }
        break;
      }
      assertFalse(route.searchFailed());
      assertTrue(System.nanoTime() < timeout, () -> start + " " + route.rejectionReason());
      Thread.sleep(10);
    }
    route.cancel();
  }
}
