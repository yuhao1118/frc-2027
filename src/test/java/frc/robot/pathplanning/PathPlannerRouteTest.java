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
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.FakeDriveIO;
import java.nio.file.Files;
import java.nio.file.Path;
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

class PathPlannerRouteTest {
  private static final Translation2d START = new Translation2d(15.1, 1.5);
  private static final Translation2d MID = new Translation2d(15.1, 2.7);
  private static final Translation2d GOAL = new Translation2d(15.2, 4);
  private final PathfindingRig rig = new PathfindingRig();
  private final PathPlannerRoute planner = rig.planner;

  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  private static Pose2d pose(Translation2d translation) {
    return new Pose2d(translation, Rotation2d.ZERO);
  }

  private void reject(String reason, Translation2d current, Translation2d... points) {
    rig.offer(points);
    planner.readInputs();
    assertFalse(planner.failed());
    assertTrue(planner.accept(pose(current), new ChassisVelocities()).isEmpty());
    assertEquals(reason, planner.rejected());
  }

  @Test
  void noCandidateOrBadGeometryCanNeverBecomeADirectRoute() {
    planner.begin(START, false);
    planner.readInputs();
    assertTrue(planner.accept(pose(START), new ChassisVelocities()).isEmpty());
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
    planner.begin(west, false);
    reject("BLOCKED_PATH", west, west, new Translation2d(9.8, 4), GOAL);
    assertEquals(2, planner.requestId());
  }

  @Test
  void candidateMustMatchFrozenStartAndCurrentPoseThenLocksOnce() {
    planner.begin(START, false);
    assertEquals(START, rig.start);
    assertEquals(GOAL, rig.goal);
    var far = new Translation2d(15.01, 1.41);
    assertTrue(planner.map().sameCell(START, far));
    reject("WRONG_START", START, far, MID, GOAL);
    var nearEdge = new Translation2d(15.199, 1.5);
    planner.begin(nearEdge, false);
    reject("WRONG_START", nearEdge, new Translation2d(15.201, 1.5), MID, GOAL);
    planner.begin(START, false);
    reject("START_DRIFT", new Translation2d(15.1, 1.551), START, MID, GOAL);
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
            .accept(now, new ChassisVelocities())
            .orElseThrow(() -> new AssertionError(planner.rejected()));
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
    assertTrue(planner.accept(now, new ChassisVelocities()).isEmpty());
  }

  @Test
  void cancellationClearsBufferedCandidateAndNoSearchRunsDuringShortMoves() {
    planner.begin(START, false);
    rig.offer(START, MID, GOAL);
    planner.readInputs();
    planner.cancel();
    assertTrue(planner.accept(pose(START), new ChassisVelocities()).isEmpty());
    rig.offer(START, MID, GOAL);
    planner.readInputs();
    planner.begin(GOAL, true);
    planner.readInputs();
    assertEquals(1, rig.reads);
    assertEquals(1, rig.submitted);
    var changed = new Translation2d(15.1, 2.1);
    planner.begin(changed, false);
    planner.readInputs();
    assertTrue(planner.accept(pose(changed), new ChassisVelocities()).isEmpty());
    assertEquals("WRONG_START", planner.rejected());
    rig.fail = true;
    planner.readInputs();
    assertTrue(planner.failed());
    planner.cancel();
    assertFalse(planner.failed());
  }

  @Test
  void cornerHintsAreReplacedEveryTimeAndNeverBlockEndpoints() {
    var corner = new Translation2d(14.9, 2.7);
    planner.begin(START, false);
    var all = rig.guards;
    assertFalse(all.isEmpty());
    assertTrue(all.stream().anyMatch(pair -> pair.getFirst().equals(corner)));
    for (var pair : all) {
      assertEquals(pair.getFirst(), pair.getSecond());
      assertTrue(planner.map().open(pair.getFirst()));
      assertFalse(planner.map().sameCell(pair.getFirst(), GOAL));
    }
    planner.begin(corner, false);
    assertEquals(corner, rig.start);
    assertEquals(all.size() - 1, rig.guards.size());
    assertTrue(
        rig.guards.stream().noneMatch(pair -> planner.map().sameCell(pair.getFirst(), corner)));
    planner.begin(START, false);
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
    assertArrayEquals(new Translation2d[] {START, MID, sample}, PathPlannerRoute.coordinates(path));
    path.getWaypoints().add(new Waypoint(null, new Translation2d(15.2, 4.01), null));
    assertEquals(3, PathPlannerRoute.coordinates(path).length);
    path.getWaypoints().add(new Waypoint(null, GOAL, null));
    assertArrayEquals(
        new Translation2d[] {START, MID, sample, GOAL}, PathPlannerRoute.coordinates(path));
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
  }

  private static void runSearch(Path root, String scenario) throws Exception {
    var output = root.resolve(scenario + ".log");
    var child =
        new ProcessBuilder(
                Path.of(System.getProperty("java.home"), "bin", "java").toString(),
                "-cp",
                System.getProperty("java.class.path"),
                "-Djava.library.path=" + System.getProperty("java.library.path"),
                PathPlannerRouteTest.class.getName(),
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
          assertFalse(PathPlannerRoute.create(mode, layout, drive).map().ready());
        }
        assertEquals(i, workers());
        var route = PathPlannerRoute.create(Mode.SIM, layout, drive);
        assertEquals(0, route.requestId());
        if (!args[0].equals("practice")) {
          assertFalse(route.map().ready());
          assertTrue(route.map().error().contains("navgrid.json"));
          assertEquals(0, workers());
          return;
        }
        assertTrue(route.map().ready(), route.map().error());
        assertEquals(1, workers());
        if (i == 0) {
          var start = new Pose2d(5, 4, Rotation2d.ZERO);
          route.begin(start.getTranslation(), false);
          long timeout = System.nanoTime() + TimeUnit.SECONDS.toNanos(3);
          while (true) {
            route.readInputs();
            var path = route.accept(start, new ChassisVelocities());
            if (path.isPresent()) {
              var poses = path.get().poses();
              assertEquals(start, poses[0]);
              assertEquals(route.map().goal(), poses[poses.length - 1]);
              assertFalse(route.map().clear(start.getTranslation(), GOAL));
              for (int p = 1; p < poses.length; p++) {
                assertTrue(
                    route.map().clear(poses[p - 1].getTranslation(), poses[p].getTranslation()));
              }
              break;
            }
            assertFalse(route.failed());
            assertTrue(System.nanoTime() < timeout, route.rejected());
            Thread.sleep(10);
          }
        }
        route.cancel();
      }
    }
  }
}
