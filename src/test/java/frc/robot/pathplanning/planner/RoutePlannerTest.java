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
import frc.robot.field.FieldAssembly;
import frc.robot.field.FieldConstants;
import frc.robot.field.NavigationFixture;
import frc.robot.pathplanning.execution.MotionChecks;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.planner.RoutePlanner.PlanningStatus;
import java.io.File;
import java.nio.file.Files;
import java.nio.file.Path;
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

class RoutePlannerTest {
  private static final Translation2d START = new Translation2d(15.1, 1.5);
  private static final Translation2d MID = new Translation2d(15.1, 2.7);
  private static final Translation2d GOAL = new Translation2d(15.2, 4);

  private final PathfindingRig rig = new PathfindingRig();
  private final RoutePlanner planner = rig.planner;
  private final Pose2d destination = pose(GOAL);

  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void brakingReservesResponseDistanceWithoutCappingCruiseSpeed() {
    var limits = PathfindingRig.model().limits();
    double acceleration = limits.maxAccelerationMPSSq();
    assertEquals(0, TrajectoryGenerator.stoppingSpeed(0, acceleration), 1e-9);

    double speed = TrajectoryGenerator.stoppingSpeed(.8, acceleration);
    double distance =
        speed * TrajectoryConfig.SETTLE_STABLE_SECONDS + speed * speed / (2 * acceleration);

    assertEquals(.8, distance, 1e-9);
    assertTrue(TrajectoryGenerator.stoppingSpeed(5, acceleration) > limits.maxVelocityMPS());
  }

  @Test
  void rejectsMoreTurnsThanTheSegmentCanComplete() {
    var stop = new Point(pose(GOAL), true, true, 2, 2, 40, null);
    var request = List.of(stop);

    planner.startPathSearch(pose(START), request, 0, planner.map()::isSegmentFree);
    rig.offerLeg();
    var zero = new ChassisVelocities();

    assertEquals(PlanningStatus.IN_PROGRESS, planner.advancePlanning(pose(START), zero));
    assertEquals(PlanningStatus.FAILED, planner.advancePlanning(pose(START), zero));
  }

  @Test
  void explicitStopRebuildsOnlyTheRemainderFromMeasuredPose() {
    var stop = new Point(pose(MID), true, true, 1.25, 1.5, 0, null);
    var goal = new Point(pose(GOAL), true, true, 2, 2, 0, null);
    var request = List.of(stop, goal);

    planner.startPathSearch(pose(START), request, 0, planner.map()::isSegmentFree);
    rig.offerLeg();
    var zero = new ChassisVelocities();

    assertEquals(PlanningStatus.IN_PROGRESS, planner.advancePlanning(pose(START), zero));

    var first =
        assertInstanceOf(TrajectorySegment.class, planner.advancePlanning(pose(START), zero));

    assertFalse(first.multiTurn());
    assertEquals(stop.pose(), first.poses()[first.poses().length - 1]);
    assertEquals(1, first.gates().size());

    var measured = new Translation2d(15.12, 2.7);
    planner.startPathSearch(pose(measured), request, 1, planner.map()::isSegmentFree);
    rig.offerLeg();

    assertEquals(PlanningStatus.IN_PROGRESS, planner.advancePlanning(pose(measured), zero));

    var second =
        assertInstanceOf(TrajectorySegment.class, planner.advancePlanning(pose(measured), zero));

    assertEquals(pose(measured), second.poses()[0]);
    assertEquals(goal.pose(), second.poses()[second.poses().length - 1]);
    assertEquals(2, second.gates().getFirst().number());
    assertEquals(stop.maxSpeed(), second.gates().getFirst().approach().maxVelocityMPS());
    assertEquals(stop.maxAccel(), second.gates().getFirst().approach().maxAccelerationMPSSq());
    assertEquals(0, second.sample(0).linearVelocity, 1e-6);

    // 首次只建到停车门。第二段转不过来时，拒绝从停车门再次发车。
    var spin = new Point(pose(GOAL), true, true, 2, 2, 40, null);
    var late = List.of(stop, spin);
    planner.startPathSearch(pose(START), late, 0, planner.map()::isSegmentFree);
    rig.offerLeg();

    assertEquals(PlanningStatus.IN_PROGRESS, planner.advancePlanning(pose(START), zero));
    assertInstanceOf(TrajectorySegment.class, planner.advancePlanning(pose(START), zero));
    planner.startPathSearch(pose(measured), late, 1, planner.map()::isSegmentFree);
    rig.offerLeg();

    assertEquals(PlanningStatus.IN_PROGRESS, planner.advancePlanning(pose(measured), zero));
    assertEquals(PlanningStatus.FAILED, planner.advancePlanning(pose(measured), zero));
  }

  @Test
  void rejectsLateBlockedPointBeforeStarting() {
    var goal = new Point(pose(GOAL), true, true, 1, 1, 0, null);
    var blocked = new Point(pose(new Translation2d(8.25, 4)), true, true, 1, 1, 0, null);

    var checks = new MotionChecks(planner.map(), null);
    assertFalse(checks.canStart(pose(START), new ChassisVelocities(), List.of(goal, blocked)));
  }

  private static Pose2d pose(Translation2d translation) {
    return new Pose2d(translation, Rotation2d.ZERO);
  }

  private void reject(Translation2d current, Translation2d... points) {
    rig.offer(points);
    planner.readPathInputs();

    assertEquals(
        PlanningStatus.IN_PROGRESS,
        planner.advancePlanning(pose(current), new ChassisVelocities()));
  }

  @Test
  void noCandidateOrBadGeometryCanNeverBecomeADirectRoute() {
    planner.startPathSearch(pose(START), destination);
    planner.readPathInputs();

    assertEquals(
        PlanningStatus.IN_PROGRESS, planner.advancePlanning(pose(START), new ChassisVelocities()));

    reject(START);
    reject(START, START, MID, new Translation2d(15.2, 4.002));
    reject(START, START, new Translation2d(15, Double.NaN), GOAL);
    reject(START, START, new Translation2d(17, 2), GOAL);

    // 原折线碰角，只有平滑后每条边都可通行才交付。
    var a = new Translation2d(14.7, 2.5);
    var b = new Translation2d(14.9, 2.7);
    assertFalse(planner.map().isSegmentFree(a, b));
    rig.offer(START, a, b, GOAL);
    planner.readPathInputs();
    var result = planner.advancePlanning(pose(START), new ChassisVelocities());
    var rounded = assertInstanceOf(TrajectorySegment.class, result).poses();

    for (int i = 1; i < rounded.length; i++) {
      assertTrue(
          planner
              .map()
              .isSegmentFree(rounded[i - 1].getTranslation(), rounded[i].getTranslation()));
    }

    var west = new Translation2d(5, 4);
    planner.startPathSearch(pose(west), destination);
    reject(west, west, new Translation2d(9.8, 4), GOAL);
  }

  @Test
  void candidateMustMatchFrozenStartAndCurrentPoseThenLocksOnce() {
    planner.startPathSearch(pose(START), destination);

    assertEquals(START, rig.start);
    assertEquals(GOAL, rig.goal);

    var far = new Translation2d(15.01, 1.41);
    assertTrue(planner.map().sharesGridCell(START, far));

    // 官方搜索缓存同格旧起点。本次只提交一次，最终轨迹从实测位置出发。
    rig.offer(far, MID, GOAL);
    planner.readPathInputs();
    var joined =
        assertInstanceOf(
            TrajectorySegment.class, planner.advancePlanning(pose(START), new ChassisVelocities()));

    assertEquals(pose(START), joined.poses()[0]);
    assertEquals(1, rig.submitted);

    var nearEdge = new Translation2d(15.199, 1.5);
    planner.startPathSearch(pose(nearEdge), destination);
    reject(nearEdge, new Translation2d(15.201, 1.5), MID, GOAL);

    planner.startPathSearch(pose(START), destination);
    var drifted = new Translation2d(15.1, 1.551);
    reject(drifted, START, MID, GOAL);

    var now = new Pose2d(15.1, 1.54, Rotation2d.fromDegrees(8));
    rig.offer(
        new Translation2d(15.12, 1.5),
        new Translation2d(15.1, 2.1),
        MID,
        new Translation2d(15.15, 3.4),
        GOAL);
    planner.readPathInputs();
    var plan =
        assertInstanceOf(
            TrajectorySegment.class, planner.advancePlanning(now, new ChassisVelocities()));

    assertTrue(plan.duration() > 0);
    assertEquals(now, plan.poses()[0]);
    assertEquals(pose(GOAL), plan.poses()[plan.poses().length - 1]);

    int reads = rig.reads;
    rig.offer(START, MID, GOAL);
    planner.readPathInputs();

    assertEquals(reads, rig.reads);
    assertEquals(PlanningStatus.IN_PROGRESS, planner.advancePlanning(now, new ChassisVelocities()));
  }

  private TrajectorySegment requestedGoal(NavigationGrid map, Translation2d offset) {
    var rig = new PathfindingRig(map);
    var planner = rig.planner;
    var start = START.plus(offset);
    var mid = MID.plus(offset);
    var requested =
        new Pose2d(new Translation2d(15.1, 3.6).plus(offset), Rotation2d.fromDegrees(-45));

    planner.startPathSearch(pose(start), requested);
    assertEquals(start, rig.start);
    assertEquals(requested.getTranslation(), rig.goal);

    rig.offer(start, mid, GOAL.plus(offset));
    planner.readPathInputs();

    assertEquals(
        PlanningStatus.IN_PROGRESS, planner.advancePlanning(pose(start), new ChassisVelocities()));

    rig.offer(
        start,
        new Translation2d(15.1, 1.9).plus(offset),
        mid,
        new Translation2d(15.1, 3.2).plus(offset),
        rig.goal);
    planner.readPathInputs();
    var result = planner.advancePlanning(pose(start), new ChassisVelocities());
    var segment = assertInstanceOf(TrajectorySegment.class, result);

    assertEquals(requested, segment.sample(segment.duration()).pose);
    assertEquals(start, map.cellCenter(75, 7));
    var corner = new Translation2d(14.9, 2.7).plus(offset);
    assertTrue(rig.guards.stream().anyMatch(hint -> hint.getFirst().equals(corner)));

    var west = new Translation2d(5, 4).plus(offset);
    planner.startPathSearch(pose(west), requested);
    rig.offer(west, new Translation2d(9.8, 4).plus(offset), rig.goal);
    planner.readPathInputs();

    assertEquals(
        PlanningStatus.IN_PROGRESS, planner.advancePlanning(pose(west), new ChassisVelocities()));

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
      var restored = b.pose.getTranslation().minus(offset);

      assertEquals(0, a.pose.getTranslation().getDistance(restored), 1e-6);
      assertEquals(0, a.pose.getRotation().minus(b.pose.getRotation()).getRadians(), 1e-6);
      assertEquals(a.fieldSpeeds.vx, b.fieldSpeeds.vx, 1e-6);
      assertEquals(a.fieldSpeeds.vy, b.fieldSpeeds.vy, 1e-6);
      assertEquals(a.fieldSpeeds.omega, b.fieldSpeeds.omega, 1e-6);
    }
  }

  private static NavigationGrid shiftedView(NavigationGrid base, Translation2d offset) {
    return new NavigationGrid() {
      public boolean ready() {
        return base.ready();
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

    var start = pose(points[0]);
    planner.startPathSearch(start, pose(points[26]));
    rig.offer(points);
    planner.readPathInputs();

    var segment =
        assertInstanceOf(
            TrajectorySegment.class, planner.advancePlanning(start, new ChassisVelocities()));
    var firstTurn = segment.poses()[10].getTranslation();
    assertTrue(firstTurn.getX() < 4 && firstTurn.getY() > 3);

    // 末段要制动，时间过半时已经开过双弯中点。按控制周期找实际经过中点的一拍。
    double middle = 0;

    while (middle < segment.duration() && segment.sample(middle).pose.getY() < points[13].getY()) {
      middle += .01;
    }

    double speed = segment.sample(middle).linearVelocity;
    double before = segment.sample(middle - .05).linearVelocity;
    double after = segment.sample(middle + .05).linearVelocity;
    assertTrue(speed > 0);
    assertTrue(speed <= Math.max(before, after));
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

    planner.startPathSearch(pose(start), destination);
    rig.offer(candidate.toArray(Translation2d[]::new));
    planner.readPathInputs();
    var plan =
        assertInstanceOf(
            TrajectorySegment.class, planner.advancePlanning(pose(start), new ChassisVelocities()));

    assertEquals(candidate.size(), plan.poses().length);

    for (int i = 0; i < candidate.size(); i++) {
      assertEquals(candidate.get(i), plan.poses()[i].getTranslation());
    }
  }

  @Test
  void cancellingStopsReadsAndTheNextRequestUsesItsOwnStart() {
    planner.startPathSearch(pose(START), destination);
    rig.offer(START, MID, GOAL);
    planner.readPathInputs();
    planner.cancel();

    rig.offer(START, MID, GOAL);
    planner.readPathInputs();

    assertEquals(1, rig.reads);
    assertEquals(1, rig.submitted);

    var changed = new Translation2d(15.1, 2.1);
    planner.startPathSearch(pose(changed), destination);
    planner.readPathInputs();

    assertEquals(
        PlanningStatus.IN_PROGRESS,
        planner.advancePlanning(pose(changed), new ChassisVelocities()));

    rig.fail = true;
    planner.readPathInputs();

    assertEquals(
        PlanningStatus.FAILED, planner.advancePlanning(pose(changed), new ChassisVelocities()));
  }

  @Tag("course")
  @Test
  void narrowCorridorKeepsBothSidesAvailableToThePlanner() {
    var map = NavigationFixture.load("2026", "2026");
    var search = new PathfindingRig(map);

    search.planner.startPathSearch(pose(new Translation2d(2.25, 4.05)), FieldConstants.GOAL);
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
    planner.startPathSearch(pose(START), destination);
    var all = rig.guards;
    var margins = all.stream().map(pair -> pair.getFirst()).toList();

    assertTrue(margins.contains(corner));
    assertTrue(margins.contains(new Translation2d(14.7, 2.5)));
    assertFalse(margins.contains(new Translation2d(14.9, 4.1)));

    for (var pair : all) {
      assertEquals(pair.getFirst(), pair.getSecond());
      assertTrue(planner.map().isCellFree(pair.getFirst()));
      assertFalse(planner.map().sharesGridCell(pair.getFirst(), GOAL));
    }

    planner.startPathSearch(pose(corner), destination);

    assertEquals(corner, rig.start);
    assertEquals(all.size() - 1, rig.guards.size());
    assertTrue(
        rig.guards.stream()
            .noneMatch(pair -> planner.map().sharesGridCell(pair.getFirst(), corner)));

    planner.startPathSearch(pose(START), destination);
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

    Files.write(file, Files.readAllBytes(Path.of("src/main/navigation/practice/navgrid.json")));
    runSearch(root, "practice");
    runSearch(root, "COMBAT_A");
    runSearch(root, "COMBAT_B");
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

    String scenario = args[0];
    Mode mode = Mode.SIM;

    if (scenario.startsWith("COMBAT")) {
      mode = Mode.valueOf(scenario);
    }

    for (int i = 0; i < 2; i++) {
      try (var layout = FieldAssembly.start(mode)) {
        var grid = layout.loadGrid(mode);
        var replay = RoutePlanner.create(grid, PathfindingRig.model(), true);

        assertSame(grid, replay.map());
        assertEquals(i, workers());

        var route = RoutePlanner.create(grid, PathfindingRig.model(), false);

        assertSame(grid, route.map());

        if (scenario.equals("missing") || scenario.equals("bad")) {
          assertFalse(grid.ready());
          assertTrue(grid.error().contains("navgrid.json"));
          assertEquals(0, workers());

          return;
        }

        assertTrue(grid.ready(), grid.error());
        assertEquals(1, workers());

        // 同一进程内再次按 Back。两个实测起点在同一格，第二次仍须从当时的实测位置出发。
        var start = new Pose2d(5.00079, 3.99948, Rotation2d.ZERO);

        if (i == 1) {
          start = new Pose2d(5.11639, 3.85910, Rotation2d.ZERO);
        }

        navigate(route, FieldConstants.GOAL, start);
      }
    }
  }

  private static void navigate(RoutePlanner route, Pose2d goal, Pose2d start)
      throws InterruptedException {
    route.startPathSearch(start, goal);
    long timeout = System.nanoTime() + TimeUnit.SECONDS.toNanos(3);

    while (true) {
      route.readPathInputs();
      var path = route.advancePlanning(start, new ChassisVelocities());

      if (path instanceof TrajectorySegment segment) {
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

      assertEquals(PlanningStatus.IN_PROGRESS, path);
      assertTrue(System.nanoTime() < timeout, start::toString);

      Thread.sleep(10);
    }

    route.cancel();
  }
}
