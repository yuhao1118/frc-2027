// 只从当次日志核对物理时间、独立位姿、滑速、碰撞和设备反馈。
// 车轮里程和车身实际位移分别计算，不能用融合结果给自己打分。
package frc.robot.drive;

import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.auto.AutoChecks;
import frc.robot.sim.WorldOptions;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.Arrays;
import java.util.List;
import org.frcsim.course.Course;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;

public final class ArenaChecks {
  private static final String PHYSICS = "RealOutputs/Simulation/Physics/";
  private static final String ARENA = "RealOutputs/Simulation/Arena/";

  private ArenaChecks() {}

  public static void valid(SimLog run, WorldOptions options) {
    var first = run.active().getFirst();
    assertEquals(options.layoutId(), first.data().get("Field/LayoutId", ""));
    assertEquals(1, first.data().get("Field/Schema", 0L));
    options
        .metadata()
        .forEach((k, v) -> assertEquals(v, first.data().get("RealMetadata/" + k, ""), k));
    double dropped = first.number(PHYSICS + "DroppedSeconds");
    long lost = first.integer(PHYSICS + "Overflow");
    double time = first.number(PHYSICS + "Time");
    double start = time;
    for (var frame : run.active()) {
      double next = frame.number(PHYSICS + "Time");
      assertTrue(next >= time && next - time < .2, "物理时间异常 " + frame.time());
      time = next;
      assertEquals(dropped, frame.number(PHYSICS + "DroppedSeconds"), "活动期间丢时 " + frame.time());
      assertEquals(lost, frame.integer(PHYSICS + "Overflow"), "事件丢失");
      assertEquals(0, frame.integer("RealOutputs/Simulation/Placements"), "物理摆位被重置");
      var pose = truth(frame);
      assertTrue(
          Double.isFinite(
              pose.getX() + pose.getY() + pose.getRotation().getRadians() + frame.modelSpeed()));
      for (double value : frame.numbers(PHYSICS + "GripUsage"))
        assertTrue(value >= 0 && value <= 1.00001);
    }
    assertEquals(run.active().getLast().time() - first.time(), time - start, .05, "时钟不一致");
    System.out.printf("物理 %.4f s，开局前丢时 %.4f s，溢出 %d 步%n", time - start, dropped, lost);
  }

  public static void tour(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var frames = run.active();
    var start = frames.getFirst();
    assertTrue(truth(start).getX() < 4 && truth(start).getY() > 3.5);
    int cross = find(frames, 0, "从下方过中线", f -> truth(f).getX() > 8.259 && truth(f).getY() < 2);
    int red = find(frames, cross, "进入红方", f -> truth(f).getX() > 12);
    int stopped = find(frames, red, "红方刹停", f -> f.modelSpeed() < .10);
    int back = find(frames, stopped, "返回蓝方", f -> truth(f).getX() < 4 && truth(f).getY() < 2);
    find(frames, back, "重回蓝方桩区", f -> truth(f).getY() > 3.6 && truth(f).getX() < 4);
    var tags = start.data().get(ARENA + "Tags", Pose3d.struct, new Pose3d[0]);
    assertEquals(14, tags.length);
    assertEquals("free", start.data().get("Course/RouteSet", ""));
    var previous = start;
    for (var f : frames) {
      assertEquals(Course.VERSION, f.data().get("Field/LayoutId", ""));
      assertArrayEquals(tags, f.data().get(ARENA + "Tags", Pose3d.struct, new Pose3d[0]));
      assertTrue(
          truth(f).getTranslation().getDistance(truth(previous).getTranslation()) < .2, "跨区跳变");
      assertEquals(0, f.integer(ARENA + "ContactCount"));
      previous = f;
    }
    System.out.printf(
        "跨区 x %.3f → %.3f → %.3f m，全程 14 张标签，零接触%n",
        truth(start).getX(), truth(frames.get(stopped)).getX(), truth(frames.getLast()).getX());
  }

  public static void north(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var frames = run.active();
    int island =
        find(
            frames,
            0,
            "上方绕行",
            f -> Math.abs(truth(f).getX() - 8.25) < .1 && truth(f).getY() > 5.45);
    int before =
        find(
            frames,
            island,
            "北柱外侧",
            f -> Math.abs(truth(f).getX() - 11.5) < .04 && truth(f).getY() > 5.69);
    int on =
        find(
            frames,
            before,
            "只有左轮压带",
            f -> Math.abs(truth(f).getX() - 12.95) < .04 && Math.abs(truth(f).getY() - 5.9) < .06);
    int after = find(frames, on, "后轮驶出", f -> truth(f).getX() > 14.25);
    var normal = frames.get(before).numbers(PHYSICS + "GripLimitNewtons");
    var partial = frames.get(on).numbers(PHYSICS + "GripLimitNewtons");
    var recovered = frames.get(after).numbers(PHYSICS + "GripLimitNewtons");
    assertEquals(4, normal.length);
    assertArrayEquals(normal, recovered, 1e-6);
    for (int wheel = 0; wheel < 4; wheel++) {
      assertTrue(normal[wheel] > 0);
      double scale = 1;
      if (wheel == 0 || wheel == 2) scale = .60;
      assertEquals(scale, partial[wheel] / normal[wheel], 1e-6);
    }
    var last = frames.getLast();
    assertEquals(0, last.integer(ARENA + "ContactCount"));
    assertTrue(last.modelSpeed() < .1);
    assertNotEquals("FINISHED", last.output("Simulation/Drill/Status"), "没走起跑线不能在停车时计分");
    System.out.printf(
        "从上方通过，单轮牵引上限 %.2f N，左轮入带 %.2f N，右轮 %.2f N，退出 %.2f N%n",
        normal[0], partial[0], partial[1], recovered[0]);
  }

  public static void obstacle(SimLog run) {
    var frames = run.active();
    var last = frames.getLast();
    System.out.printf(
        "绕柱 %s，接触 %d 次，终点 %s，过门余量 %.4f m，停车 %.4f s，%s%n",
        last.output("Simulation/Drill/Lane"),
        last.integer(ARENA + "ContactCount"),
        truth(last),
        last.number("RealOutputs/Simulation/Drill/MinimumGap"),
        last.number("RealOutputs/Simulation/Drill/Elapsed"),
        last.summary("Auto/Result", "Auto/Reason"));
    AutoChecks.finish(run, "practice-obstacle");
    assertEquals(0, last.integer(ARENA + "ContactCount"));
    assertEquals("MIDDLE", last.output("Simulation/Drill/Lane"));
    assertTrue(last.number("RealOutputs/Simulation/Drill/MinimumGap") > 0);
    assertEquals("FINISHED", last.output("Simulation/Drill/Status"));
    assertEquals("SOUTH", last.output("Simulation/Drill/IslandSide"));
    assertEquals("SOUTH", last.output("Simulation/Drill/PostSide"));
    int island =
        find(
            frames,
            0,
            "从下方绕开中央障碍",
            f -> Math.abs(truth(f).getX() - 8.25) < .1 && truth(f).getY() < 2.55);
    int gate =
        find(
            frames,
            island,
            "穿过窄门",
            f -> Math.abs(truth(f).getX() - 11.5) < .1 && Math.abs(truth(f).getY() - 4) < .15);
    find(
        frames,
        gate,
        "从南侧绕开末柱",
        f -> Math.abs(truth(f).getX() - 13.5) < .10 && truth(f).getY() < 3.23);
  }

  public static void restarted(SimLog run) {
    run.checkMode("AUTONOMOUS", "arc");
    var first = run.active().getFirst();
    assertTrue(truth(first).getX() > 2.04, "重新启动时车身应保留上段行程");
    find(
        run.active(),
        0,
        "重新跟随",
        f -> f.event("FollowTrajectory", "INITIALIZE") && f.number("RealOutputs/Auto/Phase") == 0);
    var last = run.active().getLast();
    assertEquals("Idle", last.output("Drive/Request"));
    System.out.printf(
        "第二次起步真值 %s，结果 %s，终点 %s%n",
        truth(first), last.summary("Auto/Result", "Auto/Reason"), truth(last));
    if (last.output("Auto/Result").equals("SUCCESS")) AutoChecks.finish(run, "arc");
    else assertTrue(List.of("TIMEOUT", "FAULT").contains(last.output("Auto/Result")));
  }

  public static void blocked(SimLog run) {
    run.checkMode("AUTONOMOUS", "straight");
    var frames = run.active();
    int begin = find(frames, 0, "启动跟随", f -> f.event("FollowTrajectory", "INITIALIZE"));
    int hit = hit(frames, "Block");
    assertTrue(hit > begin);
    var last = frames.getLast();
    System.out.printf(
        "挡墙后 %s，估计 x=%.3f，真值 x=%.3f%n",
        last.summary("Auto/Result", "Auto/Reason"),
        last.pose("RobotState/Pose/FusedPose").getX(),
        truth(last).getX());
    assertTrue(frames.stream().allMatch(f -> truth(f).getX() < 2.73));
    assertTrue(
        List.of("TIMEOUT", "FAULT").contains(last.output("Auto/Result")),
        "实际被墙挡住，自动意外结束 " + last.output("Auto/Result"));
    assertEquals("Idle", last.output("Drive/Request"));
  }

  public static void grip(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var frames = run.active();
    int launch = find(frames, 0, "全推", f -> f.number("Driver/Forward") > .95);
    int release = find(frames, launch, "回中", f -> Math.abs(f.number("Driver/Forward")) < .01);
    int moving = find(frames, launch, "车速达到 2 m/s", f -> f.modelSpeed() >= 2);
    int rest = find(frames, release, "停稳", f -> f.modelSpeed() < .1);
    var first = frames.get(launch);
    var last = frames.getLast();
    assertEquals(0, last.integer(ARENA + "ContactCount"), "必须在碰墙之前停下");
    var config = DriveConfig.combatA().drive();
    String condition = first.data().get("RealMetadata/SimCondition", "");
    double radius = first.number(PHYSICS + "Radius");
    double travel = truth(last).getX() - truth(first).getX();
    double peakSlip = 0;
    double maxGap = 0;
    for (var frame : frames) {
      for (double v : frame.numbers(PHYSICS + "Slip")) peakSlip = Math.max(peakSlip, Math.abs(v));
      maxGap =
          Math.max(
              maxGap,
              Math.abs(
                  wheelDistance(frame, first, radius)
                      - (truth(frame).getX() - truth(first).getX())));
    }
    double wheel = wheelDistance(last, first, radius);
    System.out.printf(
        "抓地 %s，至 2 m/s %.3f s，峰速 %.3f m/s，制动 %.3f m，滑速峰值 %.3f m/s，最大轮程差 %.3f m，轮程 %.3f m，实移 %.3f m，名义轮程 %.3f m%n",
        condition,
        frames.get(moving).time() - first.time(),
        frames.stream().mapToDouble(Frame::modelSpeed).max().orElseThrow(),
        truth(frames.get(rest)).getX() - truth(frames.get(release)).getX(),
        peakSlip,
        maxGap,
        wheel,
        travel,
        wheelDistance(last, first, config.wheelRadiusMeters()));
    assertTrue(travel > 1 && last.modelSpeed() < .1);
    if (condition.equals("slick")) {
      assertEquals(config.friction() * .5, first.number(PHYSICS + "Friction"), 1e-9);
      assertTrue(peakSlip > .25 && maxGap > .02, "激励不足以观察打滑");
    } else if (condition.equals("heavy"))
      assertEquals(config.massKg() * 1.2, first.number(PHYSICS + "MassKg"), 1e-9);
    else if (condition.equals("worn")) {
      assertEquals(config.wheelRadiusMeters() * .98, radius, 1e-9);
      assertEquals(1 / .98, wheelDistance(last, first, config.wheelRadiusMeters()) / travel, .01);
    }
  }

  private static double wheelDistance(Frame frame, Frame first, double radius) {
    var start = first.numbers(PHYSICS + "WheelAngle");
    var end = frame.numbers(PHYSICS + "WheelAngle");
    double distance = 0;
    for (int i = 0; i < 4; i++) distance += (end[i] - start[i]) * radius;
    return distance / 4;
  }

  public static void contact(SimLog run) {
    contact(run, "Island", 7.45);
  }

  public static void field(SimLog run) {
    contact(run, "MiddlePost", 12.73);
    find(
        run.active(),
        0,
        "从两柱之间穿门",
        f -> Math.abs(truth(f).getX() - 11.5) < .05 && Math.abs(truth(f).getY() - 4) < .08);
    assertTrue(
        run.active().stream()
            .noneMatch(
                f ->
                    Arrays.stream(f.strings(ARENA + "ContactPair"))
                        .anyMatch(s -> s.contains("SouthPost") || s.contains("NorthPost"))));
    // 从障碍后方直接摆车不能得到障碍项目的成绩。
    assertEquals("WAITING", run.active().getLast().output("Simulation/Drill/Status"));
  }

  public static void contact(SimLog run, String id, double bound) {
    run.checkMode("TELEOPERATED", "Teleop");
    var frames = run.active();
    int contact = hit(frames, id);
    int retreat = find(frames, contact, "倒车", f -> f.number("Driver/Forward") < -.25);
    int clear = find(frames, retreat, "已退离", f -> truth(f).getX() < bound - .25);
    assertTrue(frames.stream().allMatch(f -> truth(f).getX() < bound + .025), "穿过障碍");
    assertTrue(
        frames.subList(clear, frames.size()).stream()
            .allMatch(f -> f.strings(ARENA + "ContactPair").length == 0));
    find(frames, contact, "释放接触", f -> List.of(f.strings(ARENA + "ContactPhase")).contains("END"));
    assertTrue(
        frames.stream().allMatch(f -> f.data().get("RealOutputs/Drive/PoseReset") == null),
        "推挤时重置了位姿");
    System.out.printf(
        "接触 %s，首次 %.3f s，退离 %.3f s，最大 x %.4f m，累计法向冲量 %.2f N·s%n",
        id,
        frames.get(contact).time(),
        frames.get(clear).time(),
        frames.stream().mapToDouble(f -> truth(f).getX()).max().orElseThrow(),
        frames.stream()
            .flatMapToDouble(f -> Arrays.stream(f.numbers(ARENA + "ContactImpulse")))
            .sum());
  }

  private static int hit(List<Frame> frames, String obstacle) {
    return find(
        frames,
        0,
        "接触 " + obstacle,
        f -> {
          String[] ids = f.strings(ARENA + "ContactPair");
          String[] phases = f.strings(ARENA + "ContactPhase");
          double[] impulses = f.numbers(ARENA + "ContactImpulse");
          assertEquals(ids.length, phases.length);
          assertEquals(ids.length, impulses.length);
          for (int i = 0; i < ids.length; i++)
            if (ids[i].contains(obstacle) && phases[i].equals("BEGIN") && impulses[i] > 0)
              return true;
          return false;
        });
  }

  public static Pose2d truth(Frame f) {
    return f.pose("Simulation/GroundTruth");
  }
}
