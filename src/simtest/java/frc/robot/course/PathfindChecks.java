// 按每个启动段检查动态路线的起步、绕障、终止与驾驶权交还。
// 仅从原始整车日志读物理证据。几何判断独立于车上的寻路栅格。
package frc.robot.course;

import static frc.robot.pathplanning.input.TrajectoryConfig.*;
import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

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
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import practice.Practice;

public final class PathfindChecks {
  private static final String TRUTH = "Simulation/GroundTruth";
  private static final String FUSED = "RobotState/Pose/FusedPose";
  private static final String COMMAND = "PathfindToPose";
  private static final String PATH = "Pathfinding/";
  private static final String OUTPUT = "RealOutputs/Pathfinding/";

  private PathfindChecks() {}

  public static void acquire(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");

    for (var f : run.active()) {
      assertFalse(f.event(COMMAND, "INITIALIZE"));
      assertEquals(0, f.integer("RealOutputs/Simulation/Arena/ContactCount"));
    }

    assertTrue(run.after().getLast().flag("RealOutputs/RobotState/Pose/Precise"));
  }

  public static void returned(SimLog run) {
    acquire(run);
    var actual = run.after().getLast().pose("Simulation/GroundTruth");
    var expected = WorldOptions.read(Exercise.STANDARD).initialPose();

    assertTrue(
        actual.getTranslation().getDistance(expected.getTranslation()) < .03, actual.toString());
    assertTrue(Math.abs(actual.getRotation().minus(expected.getRotation()).getDegrees()) < 1.5);
    System.out.println("手动开回指定摆位 " + actual);
  }

  public static void threePost(SimLog run) {
    completedThreePost(run, 1);
  }

  public static void restarted(SimLog run) {
    checkPose(run.active().getFirst().pose(TRUTH), run.before().getLast().pose(TRUTH));
    completedThreePost(run, 2);
  }

  private static void completedThreePost(SimLog run, int request) {
    checkUtility(run, "practice-three-post", 4);
    var frames = run.active();
    int init = find(frames, 0, "启动", f -> f.event(COMMAND, "INITIALIZE"));
    var first = frames.get(init);

    assertEquals(request, first.integer(OUTPUT + "RequestId"));
    assertEquals(0, first.integer(OUTPUT + "Passed"));
    assertEquals(0, first.number("RealOutputs/Auto/Phase"));
    assertEquals(0, first.integer("RealOutputs/Auto/GateIndex"));
    assertEquals(1, frames.stream().filter(f -> f.event(COMMAND, "INITIALIZE")).count());
    int end = find(frames, init, "结束", f -> f.event(COMMAND, "FINISH"));
    var done = frames.get(end);

    assertEquals(
        "SUCCESS",
        done.output(PATH + "Result"),
        done.summary(PATH + "Reason", PATH + "RejectReason", PATH + "GenerationError"));
    int accept = find(frames, init, "交付三桩轨迹", f -> f.integer("RealOutputs/Auto/Gates") == 16);
    var following = frames.get(accept + 1);

    assertEquals("FOLLOWING", following.output(PATH + "Stage"));

    for (var axis : List.of("KpXy", "KpHeading")) {
      var chosen = first.number("Pathfinding/Feedback/" + axis);
      assertTrue(Double.isFinite(chosen) && chosen > 0);
      assertEquals(0, frames.get(accept).number(OUTPUT + axis));

      for (var f : frames.subList(accept + 1, end + 1)) {
        assertEquals(chosen, f.number(OUTPUT + axis));
      }
    }

    assertEquals(16, done.integer(OUTPUT + "Passed"));
    assertTrue(frames.get(accept + 1).time() - frames.get(init).time() < 1);
    var received = frames.get(accept);
    var moving = frames.subList(init, end + 1);

    assertTrue(done.time() - frames.get(init).time() <= 14);
    assertTrue(received.number(OUTPUT + "WaitSeconds") < 1);
    var goal = new Pose2d(6, 4, Rotation2d.ZERO);
    expected(received);

    // 轨迹首点必须等于交付当拍的融合位姿。这一拍仍保持停车，下一拍才开始跟随。
    checkStart(run, init, accept + 1, request == 2);
    checkMotion(moving, received, goal);
    checkStop(frames, end, goal, true);
    timing(moving, received);

    // 放线图给出门心 (x, y) 和通过方向 (dx, dy)。用真值位置和速度投影核对过门方向。
    // 同一地点会反复经过。每次从上一门通过的位置继续找，接入时提前擦过后面的门不算。
    double[][] marks = {
      {1, 5, 0, 1},
      {2, 6, 1, 0},
      {3, 5, 0, -1},
      {4, 4, 1, 0},
      {5, 5, 0, 1},
      {4, 6, -1, 0},
      {3, 5, 0, -1},
      {2, 4, -1, 0},
      {1, 5, 0, 1},
      {2, 6, 1, 0},
      {3, 5, 0, -1},
      {4, 4, 1, 0},
      {5, 5, 0, 1},
      {6, 6, 1, 0},
      {7, 5, 0, -1}
    };
    int index = accept;
    double entrance = 0;

    for (int i = 0; i < marks.length; i++) {
      double[] mark = marks[i];
      var center = new Translation2d(mark[0], mark[1]);
      int gate = i + 1;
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
                return v.vx * mark[2] + v.vy * mark[3] > .10;
              });
      assertTrue(index < end);

      if (i == 0) {
        entrance = frames.get(index).time();
      }

      int passed =
          find(frames, accept, "门事件 " + gate, f -> f.integer("RealOutputs/Auto/GateIndex") == gate);
      assertTrue(passed < end);
    }

    assertEquals(16, done.integer("RealOutputs/Auto/GateIndex"));

    // 跨 ±π 展开真值车头，终点同向不能代替转过了指定圈数。
    double rotation = 0;
    var prior = received.pose(TRUTH).getRotation();

    for (var f : frames.subList(accept, end + 1)) {
      var heading = f.pose(TRUTH).getRotation();
      rotation += heading.minus(prior).getRadians();
      prior = heading;
    }

    assertEquals(6 * 2 * Math.PI, rotation, Math.toRadians(1.5));
    System.out.printf("累计真值自转 %.4f 圈，完成 16 门%n", rotation / (2 * Math.PI));
    System.out.printf(
        "接入 %.3f s，连续变向与停车 %.3f s%n", entrance - frames.get(init).time(), done.time() - entrance);
  }

  public static void interruptedThreePost(SimLog run) {
    checkUtility(run, "practice-three-post", 4);
    disabled(run, true);
    var first = run.active().getFirst();
    var last = run.active().getLast();

    assertEquals(1, first.integer(OUTPUT + "RequestId"));
    assertEquals(8, last.integer(OUTPUT + "Passed"));
    assertEquals(8, last.integer("RealOutputs/Auto/GateIndex"));
    var angle = last.pose(FUSED).getRotation().minus(first.pose(FUSED).getRotation());
    assertTrue(angle.getDegrees() >= 10, angle.toString());
    PathClearance.verifyTravel(run, "中断与滑行");
    var stopped = run.after().getLast().pose(TRUTH);
    assertTrue(run.after().getLast().modelSpeed() < .10);
    System.out.printf(
        "第 8 门中断，车头 %.2f°，禁用后滑行 %.4f m%n",
        angle.getDegrees(),
        last.pose(TRUTH).getTranslation().getDistance(stopped.getTranslation()));
  }

  private static void checkUtility(SimLog run, String name, long station) {
    run.checkMode("UTILITY", name, station);
    long id = OpModeOption.makeId(RobotMode.UTILITY, name.hashCode());

    for (var frame : run.active()) {
      assertEquals(id, frame.integer("DriverStation/OpModeId"));
    }

    assertEquals("UTILITY", run.active().getFirst().output(PATH + "Source"));
  }

  private static void preview(Frame frame, int count) {
    assertEquals(0, frame.number("RealOutputs/Auto/Duration"));
    assertEquals(0, frame.integer("RealOutputs/Auto/Gates"));
    assertEquals(
        0,
        frame
            .data()
            .get("RealOutputs/Auto/Trajectory", Pose2d.struct, new Pose2d[] {Pose2d.ZERO})
            .length);
    assertEquals(
        count,
        frame.data().get(OUTPUT + "Waypoints", Pose2d.struct, new Pose2d[] {Pose2d.ZERO}).length);
    assertEquals("", frame.output("Auto/PreviewRejected"));
    assertEquals("", frame.output("Auto/PreviewReason"));
    assertEquals(0, frame.integer(OUTPUT + "RequestId"));
  }

  public static void menu(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var before = run.before();
    int first =
        find(before, 0, "预览单点", f -> f.output("Auto/Name").equals(PathfindScenarios.OPTION));
    long invalid = OpModeOption.makeId(RobotMode.AUTONOMOUS, PathfindScenarios.OPTION.hashCode());

    for (long id :
        List.of(
            OpModeOption.makeId(RobotMode.AUTONOMOUS, "practice-three-post".hashCode()),
            OpModeOption.makeId(RobotMode.UTILITY, "invalid-selection".hashCode()))) {
      find(
          before.subList(0, first),
          0,
          "缓存过期或错误 ID",
          f -> f.data().get("DriverStation/OpModeId", -1L) == id);
    }

    int stale =
        find(before, 0, "无效的 Auto ID", f -> f.data().get("DriverStation/OpModeId", -1L) == invalid);
    assertTrue(stale < first);
    assertTrue(
        find(before, stale, "清空选择", f -> f.data().get("DriverStation/OpModeId", -1L) == 0) < first);

    for (var f : before.subList(stale, first)) {
      assertTrue(f.output("Auto/Name").isEmpty());
      assertTrue(f.output("Auto/TrajectoryName").isEmpty());
      assertFalse(f.flag("Pathfinding/Inputs/NewPath"));
      assertNull(f.data().get("Pathfinding/Feedback/KpXy"));
      assertFalse(f.event(COMMAND, "INITIALIZE"));
    }

    int last = first;
    var preview = before.get(first);

    preview(preview, 0);

    if (preview.output("Simulation/Run/World").equals("practice")
        && !preview.data().get("Field/Course", "").equals("pathfind-short")) {
      last = find(before, first, "预览三桩", f -> f.output("Auto/Name").equals("practice-three-post"));
      preview(before.get(last), 16);
    } else {
      long threePost = OpModeOption.makeId(RobotMode.UTILITY, "practice-three-post".hashCode());
      find(
          before.subList(stale, first),
          0,
          "不适用场地的三桩 ID",
          f -> f.data().get("DriverStation/OpModeId", -1L) == threePost);

      for (var frame : before) {
        assertNotEquals("practice-three-post", frame.output("Auto/Name"));
      }
    }

    int detached = find(before, last, "断开", f -> !f.flag("DriverStation/DSAttached"));
    int again =
        find(
            before,
            detached,
            "重新选择单点",
            f -> f.output("Auto/Name").equals(PathfindScenarios.OPTION));

    preview(before.get(again), 0);
    long unknown = OpModeOption.makeId(RobotMode.UTILITY, "missing-utility".hashCode());
    assertTrue(
        find(
                before,
                detached,
                "重连缓存无效 ID",
                f -> f.data().get("DriverStation/OpModeId", -1L) == unknown)
            < again);
    assertEquals(
        before.get(first).pose("Auto/TargetPose"), before.get(again).pose("Auto/TargetPose"));
    assertEquals("", before.getLast().output("Auto/Name"));
    assertEquals("INACTIVE", before.getLast().output(PATH + "Stage"));

    for (var f : before.subList(first, before.size())) {
      assertFalse(f.event(COMMAND, "INITIALIZE"));
      assertNull(f.data().get("RealOutputs/Drive/PoseReset"));
      assertFalse(f.flag("Pathfinding/Inputs/NewPath"));
      assertEquals(0, f.integer(OUTPUT + "RequestId"));
      assertTrue(f.modelSpeed() < .02);
    }

    for (var f : run.active()) {
      assertFalse(f.event(COMMAND, "INITIALIZE"));
      assertTrue(f.modelSpeed() < .02);
    }
  }

  public static void utility(SimLog run) {
    checkUtility(run, PathfindScenarios.OPTION, 4);
    var preview = run.before().getLast();
    assertEquals(PathfindScenarios.OPTION, preview.output("Auto/Name"));
    assertTrue(preview.flag(OUTPUT + "Ready"));
    preview(preview, 0);
    int first =
        find(run.before(), 0, "预览目标", f -> f.output("Auto/Name").equals(PathfindScenarios.OPTION));

    for (var frame : run.before().subList(first, run.before().size())) {
      assertFalse(frame.event(COMMAND, "INITIALIZE"));
      assertTrue(frame.modelSpeed() < .02);
    }

    success(run, true);
  }

  public static void teleop(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    success(run, false);
    assertTrue(run.active().getLast().modelSpeed() > .05);
  }

  private static void success(SimLog run, boolean fromMenu) {
    var active = run.active();
    int init = find(active, 0, "寻路启动", f -> f.event(COMMAND, "INITIALIZE"));
    int end = find(active, init, "寻路结束", f -> f.event(COMMAND, "FINISH"));
    var done = active.get(end);

    assertEquals(
        "SUCCESS",
        done.output(PATH + "Result"),
        done.summary(PATH + "Reason", PATH + "RejectReason", PATH + "MapError"));
    assertEquals(1, active.stream().filter(f -> f.event(COMMAND, "INITIALIZE")).count());
    assertEquals(1, done.integer(OUTPUT + "RequestId"));
    assertTrue(done.time() - active.get(init).time() <= 14);
    assertTrue(done.number(OUTPUT + "WaitSeconds") < 1);
    var first = active.get(init);
    var target = expected(first);

    assertEquals(target, first.pose(PATH + "GoalPose"));

    if (fromMenu) {
      assertEquals("UTILITY", first.output(PATH + "Source"));
      assertEquals(target, run.before().getLast().pose("Auto/TargetPose"));
      assertEquals("SUCCESS", done.output("Auto/Result"));
      assertEquals(1, done.integer("RealOutputs/Auto/GateIndex"));
      assertEquals(0, done.integer(OUTPUT + "Passed"));
    } else {
      assertEquals("TELEOP", first.output(PATH + "Source"));
      assertTrue(first.flag("Driver/Pathfind"));
      assertNotEquals(PathfindScenarios.OPTION, done.output("Auto/Name"));
    }

    int accept = find(active, init, "接受首条有效路线", f -> f.output(PATH + "Stage").equals("FOLLOWING"));
    var received = active.get(accept);

    checkStart(run, init, accept, false);
    var moving = active.subList(init, end + 1);
    checkMotion(moving, received, target);
    checkStop(active, end, target, fromMenu);
    timing(moving, received);
    System.out.printf(
        "规划 %.3f s 全程 %.3f s，%.6f → %.6f s%n",
        done.number(OUTPUT + "WaitSeconds"), done.time() - first.time(), first.time(), done.time());
  }

  private static Pose2d expected(Frame f) {
    String world = f.output("Simulation/Run/World");
    String directory = world;
    var goal = new Pose2d(7.25, 4.05, Rotation2d.ZERO);

    if (world.equals("practice")) {
      directory = Practice.VERSION;
      goal = new Pose2d(15.2, 4, Rotation2d.ZERO);

      if (WorldOptions.read(Exercise.STANDARD).shortCourse()) {
        assertEquals("pathfind-short", f.data().get("Field/Course", ""));
        goal = new Pose2d(9.9, 3.1, Rotation2d.fromDegrees(-45));
      }
    }

    assertTrue(f.flag(OUTPUT + "MapReady"));
    assertEquals(f.data().get("Field/LayoutId", ""), f.data().get("Pathfinding/Map/LayoutId", ""));
    assertEquals("", f.data().get("Pathfinding/Map/ReadError", "absent"));
    var map = Path.of(f.output(PATH + "MapFile"));
    assertEquals(
        Path.of("build/sim", world, "src/main/deploy/pathplanner/navgrid.json").toAbsolutePath(),
        map);

    try {
      var source = Path.of("src/main/navigation", directory, "navgrid.json");
      assertEquals(-1, Files.mismatch(source, map));
      assertEquals(Files.readString(source), f.data().get("Pathfinding/Map/Json", ""));
    } catch (IOException error) {
      throw new UncheckedIOException(error);
    }

    return goal;
  }

  private static void checkStart(SimLog run, int init, int accept, boolean restarting) {
    var active = run.active();
    var first = active.get(init);
    var start = first.pose(PATH + "StartPose");

    assertEquals(first.pose(FUSED), start);
    assertTrue(first.flag("RealOutputs/RobotState/Pose/Precise"));
    checkPose(first.pose(TRUTH), start);
    var exercise = Exercise.STANDARD;

    if (restarting) {
      exercise = Exercise.RESTART;
    }

    if (!first.output("Simulation/Run/World").equals("practice")) {
      exercise = Exercise.PATHFIND;
    }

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

    // 多点的无遮挡区间直接生成曲线，最后一拍不要求收到后台搜索结果。
    if (accepted.output("Auto/Name").equals("practice-three-post")) {
      return;
    }

    assertTrue(accepted.flag("Pathfinding/Inputs/NewPath"));
    var raw =
        accepted
            .data()
            .get("Pathfinding/Inputs/Points", Translation2d.struct, new Translation2d[0]);
    assertTrue(raw.length > 2);
    assertTrue(raw[0].getDistance(start.getTranslation()) <= .10);
    assertTrue(
        raw[raw.length - 1].getDistance(accepted.pose(PATH + "GoalPose").getTranslation()) <= .001);
  }

  private static void checkMotion(List<Frame> frames, Frame accepted, Pose2d goal) {
    var geometry = new PathClearance(accepted);
    var points = accepted.data().get(OUTPUT + "Trajectory", Pose2d.struct, new Pose2d[0]);

    assertTrue(points.length > 2);
    assertEquals(accepted.pose(FUSED), points[0]);
    checkPose(points[points.length - 1], goal);

    if (!accepted.output("Auto/Name").equals("practice-three-post")) {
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
    assertTrue(frames.stream().anyMatch(f -> f.data().get(OUTPUT + "ReferenceSpeedMps", 0.) > 0));
    assertEquals(0., frames.getLast().number(OUTPUT + "ReferenceSpeedMps"));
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
        error <= SETTLE_POSITION_METERS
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

  private static void timing(List<Frame> moving, Frame accepted) {
    double max = 0;
    int late = 0;
    double longest = 0;

    // StepMs 包含校验和建轨。首次提交和调度前的候选接收另计，不能把所有分项直接相加。
    for (var f : moving) {
      double elapsed = f.number(OUTPUT + "StepMs");

      if (f == moving.getFirst()) {
        elapsed += f.number(OUTPUT + "SubmitMs");
      }

      if (f.time() <= accepted.time()) {
        elapsed += f.number(OUTPUT + "ReceiveMs");
      }

      max = Math.max(max, elapsed);
      double cycle = f.number("RealOutputs/LoggedOpModeRobot/FullCycleMS");

      if (cycle > 10) {
        late++;
      }

      longest = Math.max(longest, cycle);
    }

    System.out.printf(
        "主线程最多 %.3f ms，接收 %.3f 校验 %.3f 建轨 %.3f ms，全车超周期 %d/%d，最长 %.3f ms%n",
        max,
        accepted.number(OUTPUT + "ReceiveMs"),
        accepted.number(OUTPUT + "ValidateMs"),
        accepted.number(OUTPUT + "GenerateMs"),
        late,
        moving.size(),
        longest);
    assertTrue(max < 10, "寻路同步工作超周期");
  }

  public static void denied(SimLog run, long station, String reason) {
    checkUtility(run, PathfindScenarios.OPTION, station);
    var last = run.before().getLast();
    assertFalse(last.flag(OUTPUT + "Ready"));
    assertEquals(reason, last.output(PATH + "ReadyReason"));
    assertEquals(
        !reason.equals("POSE_NOT_PRECISE"), last.flag("RealOutputs/RobotState/Pose/Precise"));
    assertEquals(1, run.active().stream().filter(f -> f.event(COMMAND, "INITIALIZE")).count());
    assertEquals(1, run.active().stream().filter(f -> f.event(COMMAND, "FINISH")).count());

    for (var frame : run.active()) {
      assertEquals(0, frame.integer(OUTPUT + "RequestId"));
      assertEquals("Idle", frame.output("Drive/Request"));
      assertEquals(reason, frame.output(PATH + "Reason"));
      assertEquals("FAULT", frame.output(PATH + "Result"));
      assertEquals("EXIT", frame.output(PATH + "Stage"));
      assertEquals(0, frame.integer("RealOutputs/Simulation/Arena/ContactCount"));
      assertNull(frame.data().get("RealOutputs/Drive/PoseReset"));
      assertTrue(frame.modelSpeed() < .02);
      assertFalse(frame.flag("Pathfinding/Inputs/NewPath"));
    }
  }

  // 取消、接管和重试都必须从实际开始跟随的请求退出。逐拍检查等路、调度事件和停车。
  private static int interruption(List<Frame> frames, int from, String reason, boolean fromMenu) {
    int init = find(frames, from, "发起寻路", f -> f.event(COMMAND, "INITIALIZE"));
    var first = frames.get(init);

    assertEquals(first.pose(FUSED), first.pose(PATH + "StartPose"));
    String source = "TELEOP";

    if (fromMenu) {
      source = "UTILITY";
    }

    assertEquals(source, first.output(PATH + "Source"));
    assertEquals(!fromMenu, first.flag("Driver/Pathfind"));
    int accept = find(frames, init, "接收路径", f -> f.output(PATH + "Stage").equals("FOLLOWING"));
    assertTrue(accept > init);

    if (!first.output("Auto/Name").equals("practice-three-post")) {
      assertTrue(frames.get(accept).flag("Pathfinding/Inputs/NewPath"));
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

    int exit = find(frames, accept, "退出 " + reason, f -> f.event(COMMAND, exitEvent));
    var stopped = frames.get(exit);

    assertTrue(exit > accept);
    var running = frames.get(exit - 1);
    assertEquals("FOLLOWING", running.output(PATH + "Stage"));
    assertEquals("Velocity", running.output("Drive/Request"));
    var speed = running.velocity("RealOutputs/Drive/RequestedVelocity");
    assertTrue(Math.hypot(speed.vx, speed.vy) > .05);
    assertEquals(reason, stopped.output(PATH + "Reason"));
    assertEquals(result, stopped.output(PATH + "Result"));
    assertEquals("EXIT", stopped.output(PATH + "Stage"));
    assertEquals(first.integer(OUTPUT + "RequestId"), stopped.integer(OUTPUT + "RequestId"));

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

    System.out.printf(
        "请求 %d，%s → %s，%.6f → %.6f s，等路 %.3f s%n",
        first.integer(OUTPUT + "RequestId"),
        source,
        reason,
        first.time(),
        stopped.time(),
        stopped.number(OUTPUT + "WaitSeconds"));
    timing(frames.subList(init, exit + 1), frames.get(accept));
    return exit;
  }

  private static void checkAttempts(SimLog run, int count) {
    var frames = run.active();
    assertEquals(count, frames.stream().filter(f -> f.event(COMMAND, "INITIALIZE")).count());

    for (var f : frames) {
      assertEquals(0, f.integer("RealOutputs/Simulation/Arena/ContactCount"));
      assertNull(f.data().get("RealOutputs/Drive/PoseReset"));
    }

    for (var f : run.after()) {
      assertFalse(f.event(COMMAND, "INITIALIZE"));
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
      assertEquals(expected, f.output(PATH + "Reason"));
      assertFalse(f.flag("Pathfinding/Inputs/NewPath"));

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

  public static void disableUtility(SimLog run) {
    checkUtility(run, PathfindScenarios.OPTION, 4);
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

    assertTrue(frames.get(retry).event(COMMAND, "INITIALIZE"));
    boolean centered = false;

    for (var f : frames.subList(exit + 1, retry)) {
      assertEquals("MANUAL_OVERRIDE", f.output(PATH + "Reason"));
      assertFalse(f.flag("Pathfinding/Inputs/NewPath"));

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
    var first = frames.get(exit);
    var second = frames.get(retry);

    assertEquals(first.integer(OUTPUT + "RequestId") + 1, second.integer(OUTPUT + "RequestId"));
    assertTrue(
        first
                .pose(PATH + "StartPose")
                .getTranslation()
                .getDistance(second.pose(PATH + "StartPose").getTranslation())
            > .10);
    interruption(frames, retry, "RELEASED", false);
  }

  public static void resumed(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    checkAttempts(run, 0);
    assertEquals("INACTIVE", run.before().getLast().output(PATH + "Stage"));

    for (var f : run.active()) {
      assertEquals(7, f.integer(OUTPUT + "RequestId"));
      assertFalse(f.flag("Pathfinding/Inputs/NewPath"));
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
