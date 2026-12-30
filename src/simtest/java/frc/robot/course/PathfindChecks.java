// 按每个启动段检查动态路线的起步、绕障、终止与驾驶权交还。
// 仅从原始整车日志读物理证据。几何判断独立于车上的寻路栅格。
package frc.robot.course;

import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.Gson;
import com.google.gson.JsonParser;
import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.awt.geom.Line2D;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Predicate;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class PathfindChecks {
  // 独立于控制命令，用本次日志检查停车和穿越条件。
  private static final double SETTLE_STABLE_SECONDS = .10;
  private static final double SETTLE_ANGLE_RADIANS = Math.toRadians(1.5);
  private static final double SETTLE_SPEED_METERS_PER_SECOND = .10;
  private static final double SETTLE_OMEGA_RADIANS_PER_SECOND = .12;
  private static final double POSE_TOLERANCE_METERS = .03;
  private static final String TRUTH = "Simulation/GroundTruth";
  private static final String FUSED = "RobotState/Pose/FusedPose";
  private static final String SINGLE = "PathfindToPose";
  private static final String MULTI = "PathfindThroughPoses";
  private static final String PATH = "Pathfinding/";
  private static final String OUTPUT = "RealOutputs/Pathfinding/";

  private PathfindChecks() {}

  public static void acquire(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");

    for (var f : run.active()) {
      assertFalse(pathEvent(f, "INITIALIZE"));
      assertEquals(0, f.integer("RealOutputs/Simulation/Arena/ContactCount"));
    }

    assertTrue(run.after().getLast().flag("RealOutputs/RobotState/Pose/Precise"));
  }

  public static void returned(SimLog run) {
    acquire(run);
    var actual = run.after().getLast().pose("Simulation/GroundTruth");
    var expected = WorldOptions.read(Exercise.STANDARD).initialPose();

    assertTrue(
        actual.getTranslation().getDistance(expected.getTranslation()) < POSE_TOLERANCE_METERS,
        actual.toString());
    assertTrue(Math.abs(actual.getRotation().minus(expected.getRotation()).getDegrees()) < 1.5);
    System.out.println("手动开回指定摆位 " + actual);
  }

  public static void threePost(SimLog run, long station) {
    checkAuto(run, PathfindScenarios.THREE_POST, station);
    var frame = run.before().getLast();
    checkMap(frame);
    preview(frame, 16);
    var marks = marks(frame);
    assertArrayEquals(marks.toArray(Pose2d[]::new), poses(frame, "Waypoints"));
    var occupied = occupiedCells(frame);
    var blocked = new ArrayList<Integer>();
    for (int i = 0; i < marks.size(); i++) {
      if (occupied.test(marks.get(i).getTranslation())) {
        blocked.add(i + 1);
      }
    }
    if (frame.output("Simulation/Run/World").equals("practice")) {
      assertTrue(blocked.isEmpty(), "训练场的 16 个目标必须全部可走");
    }
    if (!blocked.isEmpty()) {
      denied(run, PathfindScenarios.THREE_POST, station, true);
      System.out.printf("本场有不可通行的必经点 %s，已拒绝出发%n", blocked);
      return;
    }

    var frames = run.active();
    int init = find(frames, 0, "启动三桩", f -> f.event(MULTI, "INITIALIZE"));
    int end = find(frames, init, "结束三桩", f -> f.event(MULTI, "FINISH"));
    var moving = frames.subList(init, end + 1);
    var done = frames.get(end);
    assertEquals(1, frames.stream().filter(f -> f.event(MULTI, "INITIALIZE")).count());
    assertEquals(0, moving.getFirst().integer(OUTPUT + "Passed"));
    assertEquals(
        "SUCCESS", done.output(PATH + "Result"), done.summary(PATH + "Reason", PATH + "Node"));
    assertEquals(15, done.integer(OUTPUT + "Passed"));
    int ready = find(moving, 0, "准备完毕", f -> f.flag(OUTPUT + "Ready"));
    checkPreparation(moving.subList(0, ready));
    assertEquals(marks.size(), moving.get(ready).integer(OUTPUT + "SearchCount"));
    System.out.printf("三桩准备 %.3f s%n", moving.get(ready).time() - moving.getFirst().time());
    // 导航返回成功后，各项证据独立核对。中途停车也要报告实际经过的点和终点误差。
    var following = moving.subList(ready, moving.size());
    assertAll(
        "三桩实测",
        () -> checkMotion(following, marks.getLast(), false),
        () -> checkStop(frames, end, marks.getLast(), true),
        () -> checkNodeSequence(following),
        () -> checkVisits(moving, marks),
        () -> timing(moving));
  }

  // 独立于 OpMode，从放线点到蓝墙与边线的实际距离计算目标。
  private static List<Pose2d> marks(Frame frame) {
    var field =
        JsonParser.parseString(frame.data().get("Field/Definition", ""))
            .getAsJsonObject()
            .getAsJsonObject("field-dimensions");
    double halfLength = field.get("length").getAsDouble() / 2;
    double halfWidth = field.get("width").getAsDouble() / 2;
    double[] x = {1.08, 2, 3, 4, 5, 4, 3, 2, 1.08, 2, 3, 4, 5, 6, 6.92, 6};
    int[] y = {5, 6, 5, 4, 5, 6, 5, 4, 5, 6, 5, 4, 5, 6, 5, 4};
    int[] yaw = {-90, 180, 90, 180, -90, 0, 90, 0, -90, 180, 90, 180, -90, 180, 90, 0};
    var marks = new ArrayList<Pose2d>();
    for (int i = 0; i < x.length; i++) {
      marks.add(new Pose2d(halfLength - x[i], halfWidth - y[i], Rotation2d.fromDegrees(yaw[i])));
    }
    return marks;
  }

  public static void restarted(SimLog run) {
    checkPose(run.active().getFirst().pose(TRUTH), run.before().getLast().pose(TRUTH));
    threePost(run, 4);
  }

  private static void checkPreparation(List<Frame> frames) {
    long searches = 0;
    for (var f : frames) {
      assertEquals("PLANNING", f.output(PATH + "Stage"));
      assertEquals(++searches, f.integer(OUTPUT + "SearchCount"));
      assertEquals(0, f.integer(OUTPUT + "Passed"));
      assertEquals(0, poses(f, "Route").length);
      assertFalse(f.flag(OUTPUT + "Ready"));
      assertEquals("Idle", f.output("Drive/Request"));
      assertTrue(f.modelSpeed() < .10);
      assertTrue(f.flag("RealOutputs/RobotState/Pose/Precise"));
      assertNull(f.data().get("RealOutputs/Drive/PoseReset"));
      assertEquals(0, f.integer("RealOutputs/Simulation/Arena/ContactCount"));
    }
  }

  public static void cancelledPlanning(SimLog run) {
    checkAuto(run, PathfindScenarios.THREE_POST, 4);
    assertTrue(run.active().getFirst().event(MULTI, "INITIALIZE"));
    checkPreparation(run.active());
    assertTrue(run.active().getLast().integer(OUTPUT + "SearchCount") < 16);
    var disabled = run.after().getFirst();
    assertTrue(disabled.event(MULTI, "INTERRUPT"));
    assertEquals("CANCELLED", disabled.output(PATH + "Result"));
    assertEquals("Idle", disabled.output("Drive/Request"));
  }

  // 每次交接只能离开一个必经点，中间允许任意个原生拐点。
  private static void checkNodeSequence(List<Frame> frames) {
    int visited = 0;
    String current = frames.getFirst().output(PATH + "Node");
    double slowest = Double.POSITIVE_INFINITY;
    for (var f : frames) {
      String next = f.output(PATH + "Node");
      if (f.integer(OUTPUT + "Passed") != visited) {
        assertEquals("visit-" + (++visited), current);
        assertNotEquals(current, next);
      }
      assertEquals(visited, f.integer(OUTPUT + "Passed"));
      assertTrue(
          next.equals("visit-" + (visited + 1)) || next.startsWith("corner-" + (visited + 1) + "-"),
          next);
      current = next;
      if (visited > 0 && visited < 15) {
        slowest = Math.min(slowest, f.modelSpeed());
      }
    }
    assertEquals("visit-16", current);
    System.out.printf("第 1 至 15 点之间最低真值速度 %.3f m/s%n", slowest);
    assertTrue(slowest > .10, "中途停车 " + slowest);
  }

  private static void checkVisits(List<Frame> frames, List<Pose2d> marks) {
    int previous = 0;
    double travel = 0;
    double rotation = 0;
    var prior = frames.getFirst().pose(TRUTH).getRotation();
    int visits = 0;
    for (int i = 1; i < frames.size(); i++) {
      var f = frames.get(i);
      var heading = f.pose(TRUTH).getRotation();
      double turn = heading.minus(prior).getDegrees();
      travel += Math.abs(turn);
      rotation += turn;
      prior = heading;
      if (f.integer(OUTPUT + "Passed") == visits) {
        continue;
      }
      var mark = marks.get(visits);
      visits++;
      assertEquals(visits, f.integer(OUTPUT + "Passed"));
      assertEquals("visit-" + visits, f.output(PATH + "PassedId"));
      assertTrue(atMark(f.pose(FUSED), mark), "第 " + visits + " 点交接时估计不达标");
      assertTrue(forward(f, mark, false) > .10);
      // 同址回访只能查上一次交接后的真值。放行以后才追上的样本无效。
      var window = frames.subList(previous + 1, i + 1);
      assertTrue(
          window.stream()
              .anyMatch(p -> atMark(p.pose(TRUTH), mark) && forward(p, mark, true) > .10),
          "第 " + visits + " 点放行前真值不达标");
      // 两个外侧的放线中心比编辑点再向外 8 cm。车身必须实际穿过中心附近。
      var center = mark.getTranslation();
      if (visits == 1 || visits == 9) {
        center = center.plus(new Translation2d(.08, 0));
      } else if (visits == 15) {
        center = center.minus(new Translation2d(.08, 0));
      }
      int visit = visits;
      var crossing = center;
      int cross =
          find(
              frames,
              previous + 1,
              "穿过放线中心 " + visit,
              p ->
                  p.pose(TRUTH).getTranslation().getDistance(crossing) <= .10
                      && forward(p, mark, true) > .10);
      assertTrue(cross <= i + 10, "经过与放行相差超过 100 ms");
      previous = i;
      System.out.printf(
          "经过 %d，t=%.3f s，真值 %s，前向 %.3f m/s%n",
          visit, f.time(), f.pose(TRUTH), forward(f, mark, true));
    }
    assertEquals(15, visits);
    System.out.printf("真值累计转角 %.2f°，净转角 %.2f°，到达第 16 点%n", travel, rotation);
  }

  private static double forward(Frame f, Pose2d mark, boolean truth) {
    String key = truth ? "RealOutputs/Simulation/TrueVelocity" : "Drive/State/Velocity";
    var pose = truth ? f.pose(TRUTH) : f.pose(FUSED);
    return f.velocity(key).toFieldRelative(pose.getRotation().minus(mark.getRotation())).vx;
  }

  private static boolean atMark(Pose2d pose, Pose2d mark) {
    return pose.getTranslation().getDistance(mark.getTranslation()) <= .10
        && Math.abs(pose.getRotation().minus(mark.getRotation()).getDegrees()) <= 1.5;
  }

  public static void interruptedThreePost(SimLog run) {
    checkAuto(run, "practice-three-post", 4);
    disabled(run, true);
    var first = run.active().getFirst();
    var last = run.active().getLast();

    assertEquals(8, last.integer(OUTPUT + "Passed"));
    var angle = last.pose(FUSED).getRotation().minus(first.pose(FUSED).getRotation());
    assertTrue(Math.abs(angle.getDegrees()) >= 10, angle.toString());
    PathClearance.verifyTravel(run, "中断与滑行");
    var stopped = run.after().getLast().pose(TRUTH);
    assertTrue(run.after().getLast().modelSpeed() < .10);
    System.out.printf(
        "第 8 点中断，车头 %.2f°，禁用后滑行 %.4f m%n",
        angle.getDegrees(),
        last.pose(TRUTH).getTranslation().getDistance(stopped.getTranslation()));
  }

  private static void checkAuto(SimLog run, String name, long station) {
    run.checkMode("AUTONOMOUS", name, station);
    long id = OpModeOption.makeId(RobotMode.AUTONOMOUS, name.hashCode());

    for (var frame : run.active()) {
      assertEquals(id, frame.integer("DriverStation/OpModeId"));
    }

    assertEquals("AUTONOMOUS", run.active().getFirst().output(PATH + "Source"));
  }

  private static void preview(Frame frame, int count) {
    assertEquals("PREVIEW", frame.output(PATH + "Stage"));
    assertEquals(0, frame.integer(OUTPUT + "Passed"));
    assertEquals(0, poses(frame, "ResolvedGoal").length);
    assertEquals(0, poses(frame, "Route").length);
    assertFalse(frame.flag(OUTPUT + "Ready"));
    assertEquals(
        count,
        frame.data().get(OUTPUT + "Waypoints", Pose2d.struct, new Pose2d[] {Pose2d.ZERO}).length);
  }

  private static Pose2d[] poses(Frame f, String key) {
    return f.data().get(OUTPUT + key, Pose2d.struct, new Pose2d[0]);
  }

  public static void menu(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var before = run.before();
    int first =
        find(before, 0, "预览单点", f -> f.output(PATH + "Name").equals(PathfindScenarios.OPTION));
    long invalid = OpModeOption.makeId(RobotMode.AUTONOMOUS, "invalid-selection".hashCode());
    int stale =
        find(before, 0, "无效的 Auto ID", f -> f.data().get("DriverStation/OpModeId", -1L) == invalid);
    assertTrue(stale < first);
    assertTrue(
        find(before, stale, "清空选择", f -> f.data().get("DriverStation/OpModeId", -1L) == 0) < first);

    for (var f : before) {
      assertFalse(f.data().get(OUTPUT + "Ready", false), "预览不能许可行驶");
    }

    for (var f : before.subList(stale, first)) {
      assertTrue(f.output(PATH + "Name").isEmpty());
      assertFalse(pathEvent(f, "INITIALIZE"));
    }

    preview(before.get(first), 0);
    int last =
        find(
            before,
            first,
            "预览三桩",
            f -> f.output(PATH + "Name").equals(PathfindScenarios.THREE_POST));
    preview(before.get(last), 16);

    int cycle =
        find(before, last, "机构联动预览", f -> f.output(PATH + "Name").equals(PathfindScenarios.CYCLE));
    preview(before.get(cycle), 0);
    int detached = find(before, cycle, "断开", f -> !f.flag("DriverStation/DSAttached"));
    int again =
        find(
            before,
            detached,
            "重新选择单点",
            f -> f.output(PATH + "Name").equals(PathfindScenarios.OPTION));

    preview(before.get(again), 0);
    long unknown = OpModeOption.makeId(RobotMode.AUTONOMOUS, "missing-auto".hashCode());
    assertTrue(
        find(
                before,
                detached,
                "重连缓存无效 ID",
                f -> f.data().get("DriverStation/OpModeId", -1L) == unknown)
            < again);
    assertEquals(
        before.get(first).pose(PATH + "TargetPose"), before.get(again).pose(PATH + "TargetPose"));
    assertEquals("", before.getLast().output(PATH + "Name"));
    assertEquals("INACTIVE", before.getLast().output(PATH + "Stage"));

    for (var f : before.subList(first, before.size())) {
      assertFalse(pathEvent(f, "INITIALIZE"));
      assertNull(f.data().get("RealOutputs/Drive/PoseReset"));
      assertTrue(f.modelSpeed() < .02);
    }

    for (var f : run.active()) {
      assertFalse(pathEvent(f, "INITIALIZE"));
      assertTrue(f.modelSpeed() < .02);
    }
  }

  public static void auto(SimLog run, long station) {
    checkAuto(run, PathfindScenarios.OPTION, station);
    var preview = run.before().getLast();
    assertEquals(PathfindScenarios.OPTION, preview.output(PATH + "Name"));
    preview(preview, 0);
    int first =
        find(
            run.before(), 0, "预览目标", f -> f.output(PATH + "Name").equals(PathfindScenarios.OPTION));

    for (var frame : run.before().subList(first, run.before().size())) {
      assertFalse(pathEvent(frame, "INITIALIZE"));
      assertTrue(frame.modelSpeed() < .02);
    }

    singleGoal(run, true);
  }

  public static void teleop(SimLog run, long station) {
    run.checkMode("TELEOPERATED", "Teleop", station);
    singleGoal(run, false);
    assertTrue(run.active().getLast().modelSpeed() > .05);
  }

  private static void singleGoal(SimLog run, boolean fromMenu) {
    var frames = run.active();
    int init = find(frames, 0, "寻路启动", f -> f.event(SINGLE, "INITIALIZE"));
    int end = find(frames, init, "寻路结束", f -> f.event(SINGLE, "FINISH"));
    var first = frames.get(init);
    var done = frames.get(end);
    checkMap(first);
    assertEquals(1, frames.stream().filter(f -> f.event(SINGLE, "INITIALIZE")).count());
    assertEquals(
        "SUCCESS",
        done.output(PATH + "Result"),
        done.summary(PATH + "Reason", PATH + "TargetPose"));
    assertEquals("SETTLED", done.output(PATH + "Reason"));
    var dimensions =
        JsonParser.parseString(first.data().get("Field/Definition", ""))
            .getAsJsonObject()
            .getAsJsonObject("field-dimensions");
    var requested =
        new Pose2d(
            dimensions.get("length").getAsDouble() / 2 - 15.2,
            dimensions.get("width").getAsDouble() / 2 - 4,
            Rotation2d.PI);
    assertEquals(requested, first.pose(PATH + "GoalPose"));
    assertEquals(0, done.integer(OUTPUT + "Passed"));
    if (fromMenu) {
      assertEquals("AUTONOMOUS", first.output(PATH + "Source"));
      assertEquals(requested, run.before().getLast().pose(PATH + "TargetPose"));
    } else {
      assertEquals("TELEOP", first.output(PATH + "Source"));
      assertTrue(first.flag("Driver/Pathfind"));
    }
    var resolved = poses(done, "ResolvedGoal");
    assertEquals(1, resolved.length);
    var goal = resolved[0];
    checkResolution(first, requested, goal);

    var moving = frames.subList(init, end + 1);
    checkMotion(moving, goal, true);
    checkStop(frames, end, goal, fromMenu);
    timing(moving);
    System.out.printf(
        "请求点 %s，落点 %s，换点 %.4f m，真值距请求 %.4f m%n",
        requested,
        goal,
        requested.getTranslation().getDistance(goal.getTranslation()),
        done.pose(TRUTH).getTranslation().getDistance(requested.getTranslation()));
  }

  private static Predicate<Translation2d> occupiedCells(Frame f) {
    var map = JsonParser.parseString(f.data().get("Pathfinding/Map/Json", "")).getAsJsonObject();
    double size = map.get("nodeSizeMeters").getAsDouble();
    var cells = new Gson().fromJson(map.get("grid"), boolean[][].class);
    return p ->
        cells[(int) Math.floor(p.getY() / size + cells.length * .5)][
            (int) Math.floor(p.getX() / size + cells[0].length * .5)];
  }

  private static void checkResolution(Frame f, Pose2d requested, Pose2d goal) {
    var occupied = occupiedCells(f);
    assertFalse(occupied.test(goal.getTranslation()));
    assertEquals(requested.getRotation(), goal.getRotation());
    if (!occupied.test(requested.getTranslation())) {
      assertEquals(requested, goal);
      return;
    }
    var map = JsonParser.parseString(f.data().get("Pathfinding/Map/Json", "")).getAsJsonObject();
    double size = map.get("nodeSizeMeters").getAsDouble();
    var cells = new Gson().fromJson(map.get("grid"), boolean[][].class);
    double nearest = Double.POSITIVE_INFINITY;
    for (int y = 0; y < cells.length; y++) {
      for (int x = 0; x < cells[y].length; x++) {
        if (!cells[y][x]) {
          var center =
              new Translation2d(
                  (x + .5 - cells[y].length * .5) * size, (y + .5 - cells.length * .5) * size);
          nearest = Math.min(nearest, center.getDistance(requested.getTranslation()));
        }
      }
    }
    assertEquals(nearest, requested.getTranslation().getDistance(goal.getTranslation()), 1e-9);
  }

  public static void cycle(SimLog run, long station) {
    var frames = run.active();
    var first = frames.getFirst();
    run.checkMode("AUTONOMOUS", PathfindScenarios.CYCLE, station);
    assertEquals(
        1, frames.stream().filter(f -> f.event("SuperstructureRoot", "INITIALIZE")).count());
    if (!first.output("Simulation/Run/World").equals("practice")) {
      assertEquals("NAVIGATION_FAILED", frames.getLast().output("PracticeCycle/Result"));
      assertTrue(frames.stream().noneMatch(f -> pathEvent(f, "INITIALIZE")));
      for (var f : frames) {
        assertEquals("Idle", f.output("Drive/Request"));
        assertEquals("IDLE", f.output("Superstructure/RequestStatus"));
      }
      return;
    }

    String condition = first.output("Simulation/Run/Condition");
    if (!condition.equals("nominal")) {
      String expected = condition.equals("settling") ? "SETTLING" : "FOLLOWING";
      assertEquals(expected, frames.getLast().output(PATH + "Stage"));
      assertTrue(
          frames.stream().allMatch(f -> f.output("Superstructure/RequestStatus").equals("IDLE")));
      assertEquals("CANCELLED", run.after().getFirst().output("PracticeCycle/Result"));
      return;
    }
    singleGoal(run, true);
    int parked = find(frames, 0, "导航停稳", f -> f.event(SINGLE, "FINISH"));
    int upper = find(frames, parked, "本次上升", f -> f.output("PracticeCycle/Stage").equals("UPPER"));
    for (var f : frames.subList(0, upper)) {
      assertEquals("IDLE", f.output("Superstructure/RequestStatus"));
    }
    int high = find(frames, upper, "上升到位", f -> f.output("PracticeCycle/Ready").equals("UPPER"));
    int lower = find(frames, high, "本次下降", f -> f.output("PracticeCycle/Stage").equals("LOWER"));
    int complete =
        find(frames, lower, "本次下降到位", f -> f.output("PracticeCycle/Ready").equals("LOWER"));
    assertTrue(upper < high && high <= lower && lower < complete);
    assertEquals("SUCCESS", frames.get(complete).output("Superstructure/RequestStatus"));
    assertEquals(1.10, frames.get(high).number("RealOutputs/Elevator/Position"), .02);
    assertEquals(.20, frames.get(complete).number("RealOutputs/Elevator/Position"), .02);
    assertEquals("SUCCESS", frames.get(complete).output("PracticeCycle/Result"));
    for (var f : frames.subList(upper, complete + 1)) {
      assertTrue(f.flag("RealOutputs/RobotState/Pose/Precise"));
      checkPose(f.pose(FUSED), first.pose(PATH + "GoalPose"));
      checkPose(f.pose(TRUTH), first.pose(PATH + "GoalPose"));
      stopped(f.velocity("Drive/State/Velocity"));
    }
    System.out.printf(
        "停车 %.3f s，上升 %.3f → %.3f s，下降 %.3f → %.3f s%n",
        frames.get(parked).time(),
        frames.get(upper).time(),
        frames.get(high).time(),
        frames.get(lower).time(),
        frames.get(complete).time());
  }

  private static void checkMap(Frame f) {
    String world = f.output("Simulation/Run/World");
    assertTrue(f.flag(OUTPUT + "MapReady"));
    assertTrue(f.flag("Pathfinding/Map/Matched"));
    assertEquals(world, f.data().get("Field/World", ""));
    assertEquals("", f.data().get("Pathfinding/Map/ReadError", "absent"));
    var map = Path.of(f.output(PATH + "MapFile"));
    assertEquals(
        Path.of("build/run", world, "src/main/deploy/pathplanner/navgrid.json").toAbsolutePath(),
        map);

    try {
      var source = Path.of("src/main/fieldmap", world, "navgrid.json");
      assertEquals(-1, Files.mismatch(source, map));
      assertEquals(Files.readString(source), f.data().get("Pathfinding/Map/Json", ""));
    } catch (IOException error) {
      throw new UncheckedIOException(error);
    }
  }

  private static void checkMotion(List<Frame> frames, Pose2d goal, boolean single) {
    var first = frames.getFirst();
    if (!first.output(PATH + "Name").equals(PathfindScenarios.CYCLE)) {
      for (var f : frames) {
        assertEquals("IDLE", f.output("Superstructure/RequestStatus"));
      }
    }
    var prior = first.pose(TRUTH);
    checkPose(prior, first.pose(FUSED));
    checkPose(prior, first.pose("Simulation/Run/Start"));
    var body = new PathClearance(first);
    if (single) {
      body.checkDetour(prior, goal);
    }
    var condition = first.output("Simulation/Run/Condition");
    boolean impact = condition.equals("crossing") || condition.equals("push");
    double impulse = 0;
    double firstHit = Double.POSITIVE_INFINITY;
    double lastHit = 0;
    double peakAngle = 0;
    double peakDistance = 0;
    for (var f : frames) {
      assertTrue(f.flag("RealOutputs/RobotState/Pose/Precise"), f::summary);
      assertNull(f.data().get("RealOutputs/Drive/PoseReset"));
      assertTrue(f.flag(OUTPUT + "Ready"));
      assertEquals(first.pose(PATH + "GoalPose"), f.pose(PATH + "GoalPose"));
      for (String key : List.of("KpXy", "KpHeading")) {
        assertTrue(first.number(OUTPUT + key) > 0);
        assertEquals(first.number(OUTPUT + key), f.number(OUTPUT + key));
      }
      var actual = f.pose(TRUTH);
      var estimated = f.pose(FUSED);
      body.measure(prior, actual, f.time());
      assertTrue(prior.getTranslation().getDistance(actual.getTranslation()) < .15, "真值跳变");
      prior = actual;
      peakDistance =
          Math.max(peakDistance, estimated.getTranslation().getDistance(actual.getTranslation()));
      peakAngle =
          Math.max(
              peakAngle,
              Math.abs(estimated.getRotation().minus(actual.getRotation()).getDegrees()));
      var pairs = f.strings("RealOutputs/Simulation/Arena/ContactPair");
      var impulses = f.numbers("RealOutputs/Simulation/Arena/ContactImpulse");
      for (int i = 0; i < pairs.length; i++) {
        assertTrue(
            impact && (pairs[i].equals("ImpactCar/Robot") || pairs[i].equals("Robot/ImpactCar")),
            "意外碰撞 " + pairs[i]);
        impulse += impulses[i];
        firstHit = Math.min(firstHit, f.time());
        lastHit = f.time();
      }
    }
    System.out.printf("估计真值差最大 %.4f m / %.2f°%n", peakDistance, peakAngle);
    if (impact) {
      assertTrue(impulse > 0, "无接触的工况无效");
      System.out.printf(
          "外力接触 %.3f → %.3f s，冲量 %.3f Ns，脱离至停车 %.3f s%n",
          firstHit, lastHit, impulse, frames.getLast().time() - lastHit);
    }
    assertAll(() -> body.verify("真值"), () -> checkPlannedRoute(frames, impact));
  }

  // 跟随器可以在转角前切目标。把交接处的两条相邻线段与车心位置一起看。
  private static void checkPlannedRoute(List<Frame> frames, boolean impact) {
    var first = frames.getFirst();
    var planned = new PathClearance(first);
    double peak = 0;
    double targetSegmentPeak = 0;
    Line2D incoming = null;
    var start = first.pose(FUSED);
    var lastTarget = first.pose(PATH + "TargetPose");
    Pose2d[] lastRoute = {};
    int changes = 0;
    for (var f : frames) {
      var actual = f.pose(TRUTH);
      var estimated = f.pose(FUSED);
      var target = f.pose(PATH + "TargetPose");
      var route = poses(f, "Route");
      assertTrue(route.length > 0);
      if (!Arrays.equals(lastRoute, route)) {
        incoming = null;
        start = estimated;
        var from = start;
        for (var next : route) {
          planned.measure(from, next, f.time());
          from = next;
        }
        lastRoute = route;
        changes++;
      } else if (!target.equals(lastTarget)) {
        incoming =
            new Line2D.Double(start.getX(), start.getY(), lastTarget.getX(), lastTarget.getY());
        start = lastTarget;
      }
      lastTarget = target;
      var segment = new Line2D.Double(start.getX(), start.getY(), target.getX(), target.getY());
      double deviation = segment.ptSegDist(actual.getX(), actual.getY());
      targetSegmentPeak = Math.max(targetSegmentPeak, deviation);
      // 视线交接时车可能仍在来路上。沿新段方向越过起点后，只量新段。
      if (incoming != null) {
        var offset = actual.getTranslation().minus(start.getTranslation());
        var direction = target.getTranslation().minus(start.getTranslation());
        if (offset.dot(direction) < 0) {
          deviation = Math.min(deviation, incoming.ptSegDist(actual.getX(), actual.getY()));
        } else {
          incoming = null;
        }
      }
      peak = Math.max(peak, deviation);
      planned.measure(estimated, target, f.time());
    }
    System.out.printf("只量当前目标段时最远 %.4f m%n", targetSegmentPeak);
    System.out.printf("几何偏离峰值 %.4f m，更换路线 %d 次%n", peak, changes - 1);
    if (!impact) {
      assertTrue(peak <= .25, "正常路径偏离超限 " + peak);
    }
    planned.verify("计划");
  }

  private static void checkStop(List<Frame> frames, int end, Pose2d target, boolean fromMenu) {
    var done = frames.get(end);
    int start = end;

    while (start > 0 && done.time() - frames.get(start).time() < SETTLE_STABLE_SECONDS - 1e-9) {
      start--;
    }

    assertTrue(done.time() - frames.get(start).time() >= SETTLE_STABLE_SECONDS - 1e-9);

    for (var f : frames.subList(start, end + 1)) {
      if (f != done) {
        assertEquals("SETTLING", f.output(PATH + "Stage"));
        assertEquals("Velocity", f.output("Drive/Request"));
        zero(f);
      }

      var pose = f.pose(FUSED);
      assertTrue(checkPose(pose, target) <= .01, "放行前未进入 1 cm 停车范围");
      var speeds = f.velocity("Drive/State/Velocity");
      stopped(speeds);
      var prediction = new Twist2d(speeds.vx * .10, speeds.vy * .10, speeds.omega * .10);
      checkPose(pose.plus(prediction.exp()), target);
    }

    // 命令结束前用车上的估计判断停稳。交还底盘后继续看物理真值，才能发现估计已到位但车仍在滑。
    int last = find(frames, end, "交还后观察 650 ms", f -> f.time() - done.time() >= .65);
    double maxTruth = 0, maxEstimate = 0, maxYaw = 0;

    for (var f : frames.subList(end, last + 1)) {
      var truth = f.pose(TRUTH);
      maxTruth = Math.max(maxTruth, checkPose(truth, target));
      maxEstimate = Math.max(maxEstimate, checkPose(f.pose(FUSED), target));
      maxYaw =
          Math.max(maxYaw, Math.abs(truth.getRotation().minus(target.getRotation()).getDegrees()));

      if (!fromMenu) {
        assertTrue(f.flag("Driver/Pathfind"));
      }

      if (!fromMenu && f.output("Drive/Request").equals("Velocity")) {
        zero(f);
      } else {
        assertEquals("Idle", f.output("Drive/Request"));
      }

      if (f.time() >= done.time() + .55) {
        stopped(f.velocity("Drive/State/Velocity"));
        stopped(f.velocity("RealOutputs/Simulation/TrueVelocity"));
      }
    }

    System.out.printf(
        "稳定 %.6f → %.6f s，停车后最大真值 %.4f m / %.3f°，估计 %.4f m%n",
        frames.get(start).time(), done.time(), maxTruth, maxYaw, maxEstimate);
  }

  private static double checkPose(Pose2d pose, Pose2d goal) {
    double error = pose.getTranslation().getDistance(goal.getTranslation());
    assertTrue(
        error <= POSE_TOLERANCE_METERS
            && Math.abs(pose.getRotation().minus(goal.getRotation()).getRadians())
                <= SETTLE_ANGLE_RADIANS,
        () -> "位姿超差 " + pose + " 目标 " + goal);
    return error;
  }

  private static void stopped(ChassisVelocities speed) {
    assertTrue(
        Math.hypot(speed.vx, speed.vy) <= SETTLE_SPEED_METERS_PER_SECOND
            && Math.abs(speed.omega) <= SETTLE_OMEGA_RADIANS_PER_SECOND,
        speed::toString);
  }

  private static void zero(Frame f) {
    var v = f.velocity("RealOutputs/Drive/RequestedVelocity");
    assertTrue(v.vx == 0 && v.vy == 0 && v.omega == 0, f::summary);
  }

  private static void timing(List<Frame> frames) {
    double start = frames.getFirst().time();
    int drive = find(frames, 0, "首次发速", f -> f.output("Drive/Request").equals("Velocity"));
    double firstVelocity = frames.get(drive).time() - start;
    assertTrue(firstVelocity < 1);

    var times = new double[frames.size()];
    int late = 0;
    int streak = 0;
    int longest = 0;
    for (int i = 0; i < frames.size(); i++) {
      double ms = frames.get(i).number("RealOutputs/LoggedOpModeRobot/FullCycleMS");
      assertTrue(Double.isFinite(ms) && ms > 0);
      times[i] = ms;
      if (ms > 10) {
        late++;
        longest = Math.max(longest, ++streak);
      } else {
        streak = 0;
      }
    }
    Arrays.sort(times);
    System.out.printf(
        "首次发速 %.3f ms，用时 %.3f s，全车 p50/p95/p99/max %.3f/%.3f/%.3f/%.3f ms，超过 10 ms %d/%d，最长连续 %d%n",
        firstVelocity * 1000,
        frames.getLast().time() - start,
        times[(int) (times.length * .50)],
        times[(int) (times.length * .95)],
        times[(int) (times.length * .99)],
        times[times.length - 1],
        late,
        frames.size(),
        longest);
  }

  public static void denied(SimLog run, long station, boolean precise) {
    denied(run, PathfindScenarios.OPTION, station, precise);
  }

  private static void denied(SimLog run, String name, long station, boolean precise) {
    checkAuto(run, name, station);
    String expectedCommand = name.equals(PathfindScenarios.THREE_POST) ? MULTI : SINGLE;

    var last = run.before().getLast();
    checkMap(last);
    assertTrue(last.flag("RealOutputs/RobotState/Pose/Healthy"));
    assertFalse(run.active().getFirst().flag(OUTPUT + "Ready"));
    assertEquals(precise, last.flag("RealOutputs/RobotState/Pose/Precise"));
    assertEquals(
        1, run.active().stream().filter(f -> f.event(expectedCommand, "INITIALIZE")).count());
    assertEquals(1, run.active().stream().filter(f -> f.event(expectedCommand, "FINISH")).count());

    for (var frame : run.active()) {
      assertEquals("Idle", frame.output("Drive/Request"));
      assertEquals("FAULT", frame.output(PATH + "Result"));
      assertEquals("EXIT", frame.output(PATH + "Stage"));
      assertEquals(0, frame.integer("RealOutputs/Simulation/Arena/ContactCount"));
      assertNull(frame.data().get("RealOutputs/Drive/PoseReset"));
      assertTrue(frame.modelSpeed() < .02);
    }
  }

  private static boolean pathEvent(Frame frame, String event) {
    return frame.event(SINGLE, event) || frame.event(MULTI, event);
  }

  // 取消、接管和重试都必须从实际开始跟随的请求退出。逐拍检查调度事件和停车。
  private static int interruption(List<Frame> frames, int from, String reason, boolean fromMenu) {
    int init = find(frames, from, "发起寻路", f -> pathEvent(f, "INITIALIZE"));
    var first = frames.get(init);

    String source = "TELEOP";

    if (fromMenu) {
      source = "AUTONOMOUS";
    }

    assertEquals(source, first.output(PATH + "Source"));
    assertEquals(!fromMenu, first.flag("Driver/Pathfind"));
    int accept = find(frames, init, "接收路径", f -> f.output(PATH + "Stage").equals("FOLLOWING"));
    if (first.event(MULTI, "INITIALIZE")) {
      checkPreparation(frames.subList(init, accept));
    } else {
      assertEquals(init, accept, "单点搜索应在命令首拍交付");
    }
    assertTrue(poses(frames.get(accept), "Route").length > 0);

    // 摇杆接管由命令主动退出，调度器记录 FINISH。松键、停用或被抢占时则记录 INTERRUPT。
    boolean override = reason.equals("MANUAL_OVERRIDE");
    String exitEvent;
    String result;

    if (override) {
      exitEvent = "FINISH";
      result = "MANUAL_OVERRIDE";
    } else {
      exitEvent = "INTERRUPT";
      result = "CANCELLED";
    }

    int exit = find(frames, accept, "退出 " + reason, f -> pathEvent(f, exitEvent));
    var stopped = frames.get(exit);

    assertTrue(exit > accept);
    var running = frames.get(exit - 1);
    assertEquals("FOLLOWING", running.output(PATH + "Stage"));
    assertEquals("Velocity", running.output("Drive/Request"));
    var speed = running.velocity("RealOutputs/Drive/RequestedVelocity");
    assertTrue(Math.hypot(speed.vx, speed.vy) > .05);
    assertEquals(result, stopped.output(PATH + "Result"));
    assertEquals("EXIT", stopped.output(PATH + "Stage"));

    switch (reason) {
      case "RELEASED" -> {
        assertFalse(stopped.flag("Driver/Pathfind"));
        assertTrue(stopped.event("TeleopDrive", "INITIALIZE"));
        zero(stopped);
      }
      case "LOCKED" -> {
        assertTrue(stopped.flag("Driver/XLock"));
        assertTrue(stopped.event("LockWheels", "INITIALIZE"));
        assertEquals("Brake", stopped.output("Drive/Request"));
      }
      case "DISABLED" -> {
        assertFalse(stopped.flag("DriverStation/Enabled"));
        assertEquals("Idle", stopped.output("Drive/Request"));
      }
      case "DISCONNECTED" -> {
        assertFalse(stopped.flag("Driver/Connected"));
        assertEquals("Idle", stopped.output("Drive/Request"));
      }
      case "MANUAL_OVERRIDE" -> {
        assertTrue(stopped.flag("Driver/Pathfind"));
        assertTrue(stopped.number("Driver/Forward") < -.25);
        assertEquals("Idle", stopped.output("Drive/Request"));
      }
      default -> fail(reason);
    }

    System.out.printf("%s → %s，%.6f → %.6f s%n", source, reason, first.time(), stopped.time());
    timing(frames.subList(init, exit + 1));
    return exit;
  }

  private static void checkAttempts(SimLog run, int count) {
    var frames = run.active();
    assertEquals(count, frames.stream().filter(f -> pathEvent(f, "INITIALIZE")).count());

    for (var f : frames) {
      assertEquals(0, f.integer("RealOutputs/Simulation/Arena/ContactCount"));
      assertNull(f.data().get("RealOutputs/Drive/PoseReset"));
    }

    for (var f : run.after()) {
      assertFalse(pathEvent(f, "INITIALIZE"));
      assertEquals("Idle", f.output("Drive/Request"));
      assertEquals(0, f.integer("RealOutputs/Simulation/Arena/ContactCount"));
    }
  }

  private static void backward(Frame f) {
    assertTrue(f.flag("Driver/Connected"));
    assertEquals("Velocity", f.output("Drive/Request"));
    assertTrue(f.velocity("RealOutputs/Drive/RequestedVelocity").vx < -.01);
  }

  public static void cancel(SimLog run, String expected) {
    run.checkMode("TELEOPERATED", "Teleop");

    if (expected.equals("DISABLED")) {
      disabled(run, false);
      return;
    }

    checkAttempts(run, 1);
    var frames = run.active();
    int exit = interruption(frames, 0, expected, false);
    boolean resumed = false;

    for (var f : frames.subList(exit, frames.size())) {
      assertEquals("CANCELLED", f.output(PATH + "Result"));

      if (expected.equals("LOCKED")) {
        assertEquals("Brake", f.output("Drive/Request"));
      } else if (!f.flag("Driver/Connected")) {
        assertEquals("Idle", f.output("Drive/Request"));
      } else if (f.number("Driver/Forward") < -.25) {
        backward(f);
        resumed = true;
      } else {
        assertEquals("Velocity", f.output("Drive/Request"));
        zero(f);
      }
    }

    assertEquals(expected.equals("DISCONNECTED"), resumed);
  }

  public static void disableAuto(SimLog run) {
    checkAuto(run, PathfindScenarios.OPTION, 4);
    disabled(run, true);
  }

  private static void disabled(SimLog run, boolean fromMenu) {
    checkAttempts(run, 1);
    var frames = new ArrayList<>(run.active());
    frames.add(run.after().getFirst());
    assertEquals(run.active().size(), interruption(frames, 0, "DISABLED", fromMenu));
  }

  public static void retry(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    checkAttempts(run, 2);
    var frames = run.active();
    int exit = interruption(frames, 0, "MANUAL_OVERRIDE", false);
    int released = find(frames, exit, "全部释放", f -> !f.flag("Driver/Pathfind"));
    int retry = find(frames, released, "重新按下", f -> f.flag("Driver/Pathfind"));

    assertTrue(frames.get(retry).event(SINGLE, "INITIALIZE"));
    boolean centered = false;

    for (var f : frames.subList(exit + 1, retry)) {
      assertEquals("MANUAL_OVERRIDE", f.output(PATH + "Result"));

      if (f.number("Driver/Forward") < -.25) {
        backward(f);
      } else {
        zero(f);

        if (f.flag("Driver/Pathfind")) {
          centered = true;
        }
      }
    }

    assertTrue(centered);
    int initial = find(frames, 0, "首次启动", f -> f.event(SINGLE, "INITIALIZE"));
    var first = frames.get(initial);
    var second = frames.get(retry);

    assertTrue(
        first.pose(FUSED).getTranslation().getDistance(second.pose(FUSED).getTranslation()) > .10);
    interruption(frames, retry, "RELEASED", false);
  }

  public static void resumed(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    checkAttempts(run, 0);
    assertEquals("INACTIVE", run.before().getLast().output(PATH + "Stage"));

    for (var f : run.active()) {
      assertEquals("Velocity", f.output("Drive/Request"));

      if (f.number("Driver/Forward") < -.25) {
        backward(f);
      } else {
        zero(f);
      }
    }

    assertTrue(run.active().getLast().modelSpeed() > .05);
  }
}
