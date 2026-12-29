// 按每个启动段检查动态路线的起步、绕障、终止与驾驶权交还。
// 仅从原始整车日志读物理证据。几何判断独立于车上的寻路栅格。
package frc.robot.course;

import static frc.robot.pathplanning.input.TrajectoryConfig.*;
import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.Gson;
import com.google.gson.JsonParser;
import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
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
  // 3 cm 只用于整车日志验收。车上持稳条件见 GatedTrajectoryFollower。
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

  public static void threePost(SimLog run) {
    // 用日志中的原始网格独立核对门序。不能拿程序自己的 Ready 来决定期望结果。
    var frame = run.before().getLast();
    preview(frame, 16);
    var occupied = occupiedCells(frame);
    var gates = editorPoints(frame);
    var blocked = new ArrayList<Integer>();

    for (int i = 0; i < gates.size(); i++) {
      var p = gates.get(i);

      if (occupied.test(p.getTranslation())) {
        blocked.add(i + 1);
      }
    }

    if (frame.output("Simulation/Run/World").equals("practice")) {
      assertTrue(blocked.isEmpty(), "练习场的 16 门必须全部可走");
    }

    if (!blocked.isEmpty()) {
      assertFalse(occupied.test(frame.pose(FUSED).getTranslation()));
      denied(run, PathfindScenarios.THREE_POST, 4, true);
      System.out.printf("三桩起点可通行，禁行门 %s，未发速%n", blocked);
      return;
    }

    completedThreePost(run, gates);
  }

  // 从编辑文件核对预览里的实际点序。放线检查与年度禁行检查共用这一个来源。
  private static List<Pose2d> editorPoints(Frame frame) {
    var source = frame.data().get("Pathfinding/Editor/practice-three-post/Source", "");
    var params = JsonParser.parseString(source).getAsJsonObject().getAsJsonObject("params");
    var preview = frame.data().get(OUTPUT + "Waypoints", Pose2d.struct, new Pose2d[0]);
    var points = new ArrayList<Pose2d>();

    for (var entry : params.getAsJsonArray("waypoints")) {
      var gate = entry.getAsJsonObject();
      double x = gate.getAsJsonObject("x").get("val").getAsDouble();
      double y = gate.getAsJsonObject("y").get("val").getAsDouble();
      assertTrue(gate.get("fixHeading").getAsBoolean());
      double angle = gate.getAsJsonObject("heading").get("val").getAsDouble();
      points.add(new Pose2d(x, y, Rotation2d.fromRadians(angle)));
    }

    assertEquals(16, points.size());
    assertEquals(points, List.of(preview));
    return points;
  }

  public static void restarted(SimLog run) {
    checkPose(run.active().getFirst().pose(TRUTH), run.before().getLast().pose(TRUTH));
    completedThreePost(run, editorPoints(run.before().getLast()));
  }

  private static void completedThreePost(SimLog run, List<Pose2d> marks) {
    checkAuto(run, "practice-three-post", 4);
    var frames = run.active();
    int init = find(frames, 0, "启动", f -> f.event(MULTI, "INITIALIZE"));
    var first = frames.get(init);

    assertEquals(0, first.integer(OUTPUT + "Passed"));
    assertEquals(0, first.number(OUTPUT + "Phase"));
    assertEquals(1, frames.stream().filter(f -> f.event(MULTI, "INITIALIZE")).count());
    int end = find(frames, init, "结束", f -> f.event(MULTI, "FINISH"));
    var done = frames.get(end);

    assertEquals(
        "SUCCESS",
        done.output(PATH + "Result"),
        done.summary(PATH + "Stage", "RobotState/Pose/Quality", PATH + "GenerationError"));
    int accept = find(frames, init, "交付三桩轨迹", PathfindChecks::hasTrajectory);
    var following = frames.get(accept + 1);

    assertEquals("FOLLOWING", following.output(PATH + "Stage"));

    for (var key : List.of("KpXy", "KpHeading", "AngularVelocityLeadSeconds")) {
      var chosen = first.number("Pathfinding/Feedback/" + key);
      assertTrue(Double.isFinite(chosen), key);
      if (key.equals("AngularVelocityLeadSeconds")) {
        assertTrue(chosen >= 0, key);
      } else {
        assertTrue(chosen > 0, key);
      }
      assertEquals(0, frames.get(accept).number(OUTPUT + key));

      for (var f : frames.subList(accept + 1, end + 1)) {
        assertEquals(chosen, f.number(OUTPUT + key));
      }
    }

    assertEquals(16, done.integer(OUTPUT + "Passed"));
    var received = frames.get(accept);
    var moving = frames.subList(init, end + 1);

    var goal = marks.getLast();
    checkMap(received);

    // 轨迹首点必须等于交付当拍的融合位姿。这一拍仍保持停车，下一拍才开始跟随。
    checkStart(run, init, accept + 1);
    checkMotion(moving, received, goal);
    checkStop(frames, end, goal, true);
    timing(moving);

    // 放线图以米为格，外侧编辑点内收 8 cm。按到下一门的方向检查实测穿线速度。
    // 桩列 y=5 上的门南北穿越，其余门东西穿越。重复地点从上一次通过位置继续找。
    int index = accept;
    int passed = accept;
    double entrance = 0;

    for (int i = 0; i < marks.size() - 1; i++) {
      var mark = marks.get(i);
      var center = new Translation2d(Math.rint(mark.getX()), Math.rint(mark.getY()));
      var next = marks.get(i + 1).getTranslation().minus(center);
      int gate = i + 1;
      // 只计上次放行后到本次放行为止的真值，不借用重复地点或事后补到的样本。
      int from = passed + 1;
      passed = find(frames, from, "门事件 " + gate, f -> f.integer(OUTPUT + "Passed") == gate);
      assertTrue(passed < end);
      assertTrue(atMark(frames.get(passed).pose(FUSED), mark), "第 " + gate + " 门放行时定位未达标");
      assertTrue(
          frames.subList(from, passed + 1).stream().anyMatch(f -> atMark(f.pose(TRUTH), mark)),
          "第 " + gate + " 门放行前真值位置和朝向未同时达标");

      index =
          find(
              frames,
              index,
              "穿过第 " + gate + " 门",
              frame -> {
                var p = frame.pose(TRUTH);

                if (p.getTranslation().getDistance(center) > .10) {
                  return false;
                }

                var v =
                    frame
                        .velocity("RealOutputs/Simulation/TrueVelocity")
                        .toFieldRelative(p.getRotation());
                if (center.getY() == 5) {
                  return v.vy * Math.signum(next.getY()) > .10;
                }

                return v.vx * Math.signum(next.getX()) > .10;
              });
      assertTrue(index < end);

      if (i == 0) {
        entrance = frames.get(index).time();
      }
    }

    // 记录转过的总角度和净转角。逐点位置、车头和末点停车已分别核对。
    double travel = 0;
    double rotation = 0;
    var prior = received.pose(TRUTH).getRotation();

    for (var f : frames.subList(accept, end + 1)) {
      var heading = f.pose(TRUTH).getRotation();
      double change = heading.minus(prior).getDegrees();
      rotation += change;
      travel += Math.abs(change);
      prior = heading;
    }

    System.out.printf("真值累计转角 %.2f°，净转角 %.2f°，完成 16 门%n", travel, rotation);
    System.out.printf(
        "接入 %.3f s，连续变向与停车 %.3f s%n", entrance - frames.get(init).time(), done.time() - entrance);
  }

  private static boolean atMark(Pose2d pose, Pose2d mark) {
    return pose.getTranslation().getDistance(mark.getTranslation()) <= PASS_TOLERANCE_METERS
        && Math.abs(pose.getRotation().minus(mark.getRotation()).getRadians())
            <= SETTLE_ANGLE_RADIANS;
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
        "第 8 门中断，车头 %.2f°，禁用后滑行 %.4f m%n",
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
    assertEquals(
        0,
        frame.data().get(OUTPUT + "Trajectory", Pose2d.struct, new Pose2d[] {Pose2d.ZERO}).length);
    assertEquals(
        count,
        frame.data().get(OUTPUT + "Waypoints", Pose2d.struct, new Pose2d[] {Pose2d.ZERO}).length);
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
      assertNull(f.data().get(OUTPUT + "Ready"), "预览期间不应写启动许可");
    }

    for (var f : before.subList(stale, first)) {
      assertTrue(f.output(PATH + "Name").isEmpty());
      assertEquals(0, candidate(f).length);
      assertNull(f.data().get("Pathfinding/Feedback/KpXy"));
      assertNull(f.data().get("Pathfinding/Feedback/AngularVelocityLeadSeconds"));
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

    int detached = find(before, last, "断开", f -> !f.flag("DriverStation/DSAttached"));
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
      assertEquals(0, candidate(f).length);
      assertTrue(f.modelSpeed() < .02);
    }

    for (var f : run.active()) {
      assertFalse(pathEvent(f, "INITIALIZE"));
      assertTrue(f.modelSpeed() < .02);
    }
  }

  public static void auto(SimLog run) {
    checkAuto(run, PathfindScenarios.OPTION, 4);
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

  public static void teleop(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    singleGoal(run, false);
    assertTrue(run.active().getLast().modelSpeed() > .05);
  }

  private static void singleGoal(SimLog run, boolean fromMenu) {
    var active = run.active();
    int init = find(active, 0, "寻路启动", f -> f.event(SINGLE, "INITIALIZE"));
    int end = find(active, init, "寻路结束", f -> f.event(SINGLE, "FINISH"));
    var done = active.get(end);

    var first = active.get(init);
    checkMap(first);
    var target = new Pose2d(15.2, 4, Rotation2d.ZERO);

    assertEquals(target, first.pose(PATH + "GoalPose"));

    if (fromMenu) {
      assertEquals("AUTONOMOUS", first.output(PATH + "Source"));
      assertEquals(target, run.before().getLast().pose(PATH + "TargetPose"));
    } else {
      assertEquals("TELEOP", first.output(PATH + "Source"));
      assertTrue(first.flag("Driver/Pathfind"));
    }

    assertEquals(PathfindScenarios.OPTION, done.output(PATH + "Name"));
    assertEquals(0, done.integer(OUTPUT + "Passed"));

    var occupied = occupiedCells(first);

    if (occupied.test(target.getTranslation())) {
      assertTrue(first.flag("RealOutputs/RobotState/Pose/Precise"));
      assertFalse(occupied.test(first.pose(FUSED).getTranslation()));
      assertFalse(first.flag(OUTPUT + "Ready"));
      assertEquals("FAULT", done.output(PATH + "Result"));
      assertEquals(init, end);
      assertEquals(1, active.stream().filter(f -> f.event(SINGLE, "INITIALIZE")).count());

      for (var frame : active.subList(init, active.size())) {
        if (!fromMenu && !frame.flag("Driver/Pathfind")) {
          break;
        }

        assertEquals(0, candidate(frame).length);
        assertFalse(hasTrajectory(frame));
        assertTrue(frame.modelSpeed() < .02);
        assertEquals(0, frame.integer("RealOutputs/Simulation/Arena/ContactCount"));
        if (!fromMenu && frame.output("Drive/Request").equals("Velocity")) {
          zero(frame);
        } else {
          assertEquals("Idle", frame.output("Drive/Request"));
        }
      }

      System.out.println("终点禁行，未搜索，已停车");
      return;
    }

    assertTrue(first.flag(OUTPUT + "Ready"));
    assertEquals(
        "SUCCESS",
        done.output(PATH + "Result"),
        done.summary(PATH + "Stage", "RobotState/Pose/Quality", PATH + "MapError"));
    assertEquals(1, active.stream().filter(f -> f.event(SINGLE, "INITIALIZE")).count());
    int accept = find(active, init, "接受首条有效路线", f -> f.output(PATH + "Stage").equals("FOLLOWING"));
    var received = active.get(accept);

    checkStart(run, init, accept);
    var moving = active.subList(init, end + 1);
    checkMotion(moving, received, target);
    checkStop(active, end, target, fromMenu);
    timing(moving);
    System.out.printf(
        "全程 %.3f s，%.6f → %.6f s%n", done.time() - first.time(), first.time(), done.time());
  }

  // 从日志原图按格距换算下标，独立于机器人使用的 NavigationGrid。
  private static Predicate<Translation2d> occupiedCells(Frame f) {
    var source = f.data().get("Pathfinding/Map/Json", "");
    var map = JsonParser.parseString(source).getAsJsonObject();
    double size = map.get("nodeSizeMeters").getAsDouble();
    var cells = new Gson().fromJson(map.get("grid"), boolean[][].class);
    return p -> cells[(int) (p.getY() / size)][(int) (p.getX() / size)];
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

  private static void checkStart(SimLog run, int init, int accept) {
    var active = run.active();
    var first = active.get(init);
    var start = first.pose(FUSED);

    assertTrue(first.flag("RealOutputs/RobotState/Pose/Precise"));
    checkPose(first.pose(TRUTH), start);
    var exercise = Exercise.valueOf(first.output("Simulation/Run/Exercise"));
    checkPose(first.pose(TRUTH), WorldOptions.read(exercise).initialPose());
    System.out.printf(
        "起点估计 (%.4f, %.4f, %.3f°)，真值 %s%n",
        start.getX(), start.getY(), start.getRotation().getDegrees(), first.pose(TRUTH));
    checkPose(run.before().getLast().pose(FUSED), start);
    assertTrue(accept > init);

    for (Frame f : active.subList(init, accept)) {
      assertEquals("WAITING", f.output(PATH + "Stage"));
      assertEquals("Idle", f.output("Drive/Request"));
      assertTrue(f.modelSpeed() < .02);
    }

    var accepted = active.get(accept);

    for (var f : active) {
      assertNull(f.data().get("RealOutputs/Drive/PoseReset"), "寻路不得重置位姿");
      assertEquals(0, f.integer("RealOutputs/Simulation/Arena/ContactCount"));
    }

    // 三桩逐门取候选，最后一门收到后统一建轨。
    if (accepted.output(PATH + "Name").equals("practice-three-post")) {
      var gates = editorPoints(run.before().getLast());
      int next = 0;

      for (var frame : active.subList(init, accept)) {
        var raw = candidate(frame);

        if (raw.length > 1
            && next < gates.size()
            && raw[raw.length - 1].getDistance(gates.get(next).getTranslation()) <= .001) {
          next++;
        }
      }

      assertEquals(gates.size(), next);
      return;
    }

    var raw = candidate(accepted);
    assertTrue(raw.length > 2);
    assertTrue(
        raw[raw.length - 1].getDistance(accepted.pose(PATH + "GoalPose").getTranslation()) <= .001);
  }

  private static void checkMotion(List<Frame> frames, Frame accepted, Pose2d goal) {
    var geometry = new PathClearance(accepted);
    var points = accepted.data().get(OUTPUT + "Trajectory", Pose2d.struct, new Pose2d[0]);

    assertTrue(points.length > 2);
    assertEquals(accepted.pose(FUSED), points[0]);
    checkPose(points[points.length - 1], goal);

    if (!accepted.output(PATH + "Name").equals("practice-three-post")) {
      geometry.checkDetour(points[0], goal);
    }

    for (int i = 1; i < points.length; i++) {
      geometry.measure(points[i - 1], points[i], i);
    }

    geometry.verify("建轨");
    var reference = new PathClearance(accepted);
    var actual = new PathClearance(accepted);
    var previous = frames.getFirst();
    var model = DriveConfig.combatA().drive();
    double maxError = 0;

    for (var f : frames) {
      assertTrue(f.flag("RealOutputs/RobotState/Pose/Precise"));
      // 控制时钟按微秒取整。提前过点也不能跳过中间的参考。
      double advance = f.number(OUTPUT + "Phase") - previous.number(OUTPUT + "Phase");
      assertTrue(advance >= 0 && advance <= f.time() - previous.time() + 1e-6, f::summary);
      actual.measure(previous.pose(TRUTH), f.pose(TRUTH), f.time());
      reference.measure(previous.pose(PATH + "TargetPose"), f.pose(PATH + "TargetPose"), f.time());

      if (f.output("Drive/Request").equals("Velocity")) {
        var request = f.velocity("RealOutputs/Drive/RequestedVelocity");
        assertTrue(Math.hypot(request.vx, request.vy) <= model.maxVelocity() + 1e-9);
        assertTrue(Math.abs(request.omega) <= model.maxOmega() + 1e-9);
      }

      maxError = Math.max(maxError, f.number(OUTPUT + "ErrorMeters"));
      previous = f;
    }

    System.out.printf("最大跟随误差 %.4f m%n", maxError);
    assertTrue(maxError <= .25);
    reference.verify("参考");
    actual.verify("真值");
  }

  private static void checkStop(List<Frame> frames, int end, Pose2d target, boolean fromMenu) {
    var done = frames.get(end);
    int start = end;

    while (start > 0 && done.time() - frames.get(start).time() < SETTLE_STABLE_SECONDS) {
      start--;
    }

    assertTrue(done.time() - frames.get(start).time() >= SETTLE_STABLE_SECONDS);

    for (var f : frames.subList(start, end + 1)) {
      if (f != done) {
        assertEquals("SETTLING", f.output(PATH + "Stage"));
        assertEquals("Velocity", f.output("Drive/Request"));
        zero(f);
      }

      var pose = f.pose(FUSED);
      checkPose(pose, target);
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

  private static Translation2d[] candidate(Frame frame) {
    return frame
        .data()
        .get("Pathfinding/Inputs/Points", Translation2d.struct, new Translation2d[0]);
  }

  private static boolean hasTrajectory(Frame frame) {
    return frame.data().get(OUTPUT + "Trajectory", Pose2d.struct, new Pose2d[0]).length > 0;
  }

  // 从调度启动到实际交付、发速。框架周期包含整车工作，不能当成寻路的独占耗时。
  private static void timing(List<Frame> moving) {
    double start = moving.getFirst().time();
    int delivery = find(moving, 0, "轨迹交付", PathfindChecks::hasTrajectory);
    int drive = find(moving, 0, "首次发速", f -> f.output("Drive/Request").equals("Velocity"));
    double wait = moving.get(delivery).time() - start;
    double firstVelocity = moving.get(drive).time() - start;

    assertTrue(delivery <= drive);
    assertTrue(firstVelocity < 1);

    int late = 0;
    double longest = 0;

    for (var f : moving) {
      double cycle = f.number("RealOutputs/LoggedOpModeRobot/FullCycleMS");
      assertTrue(Double.isFinite(cycle) && cycle > 0);

      if (cycle > 10) {
        late++;
      }

      longest = Math.max(longest, cycle);
    }

    System.out.printf(
        "交付 %.3f ms，首次发速 %.3f ms，全车超周期 %d/%d，最长 %.3f ms%n",
        wait * 1000, firstVelocity * 1000, late, moving.size(), longest);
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
      assertEquals(0, candidate(frame).length);
    }
  }

  private static boolean pathEvent(Frame frame, String event) {
    return frame.event(SINGLE, event) || frame.event(MULTI, event);
  }

  // 取消、接管和重试都必须从实际开始跟随的请求退出。逐拍检查等路、调度事件和停车。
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
    assertTrue(accept > init);

    if (!first.output(PATH + "Name").equals("practice-three-post")) {
      assertTrue(candidate(frames.get(accept)).length > 0);
    }

    for (var f : frames.subList(init, accept)) {
      assertEquals("WAITING", f.output(PATH + "Stage"));
      assertEquals("Idle", f.output("Drive/Request"));
    }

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
      assertEquals(0, candidate(f).length);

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
      assertEquals(0, candidate(f).length);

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
      assertEquals(0, candidate(f).length);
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
