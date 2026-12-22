// 只从当次日志核对物理时间、独立位姿、滑速、碰撞和设备反馈。
// 车轮里程和车身实际位移分别计算，不能用融合结果给自己打分。
package frc.robot.drive;

import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.auto.AutoChecks;
import frc.robot.course.CourseChecks;
import frc.robot.field.Season;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import frc.sim.combata.WorldOptions;
import frc.sim.combata.WorldOptions.Exercise;
import java.util.Arrays;
import java.util.List;
import org.frcsim.course.Course;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;

public final class ArenaChecks {
  private static final String PHYSICS = "RealOutputs/Simulation/Physics/";
  private static final String ARENA = "RealOutputs/Simulation/Arena/";

  private ArenaChecks() {}

  public static void valid(SimLog run, WorldOptions options) {
    var first = run.active().getFirst();
    assertEquals(options.layoutId(), first.data().get("Field/LayoutId", ""));
    assertEquals(2, first.data().get("Field/Schema", 0L));
    assertEquals("MuJoCo", first.output("Simulation/Run/Engine"));
    assertEquals(options.world(), first.output("Simulation/Run/World"));
    assertEquals(options.condition(), first.output("Simulation/Run/Condition"));
    assertEquals(options.exercise().name(), first.output("Simulation/Run/Exercise"));
    assertEquals(options.battery(), first.output("Simulation/Run/Battery"));
    assertEquals(options.opponent().name(), first.output("Simulation/Run/Defender"));
    assertEquals(options.seed(), first.integer("RealOutputs/Simulation/Run/Seed"));
    assertEquals(RampStep.STEP, first.number("RealOutputs/Simulation/Run/StepSeconds"));
    assertEquals(
        options.frameClearanceMm(), first.number("RealOutputs/Simulation/Run/FrameClearanceMm"));
    var config = DriveConfig.combatA().drive();
    assertEquals(
        config.wheelRadiusMeters() - options.tires().wearMm() / 1000,
        first.number(PHYSICS + "Radius"),
        1e-10);
    assertEquals(
        config.friction() * options.tires().grip(), first.number(PHYSICS + "Friction"), 1e-10);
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
      assertTrue(
          frame.flag(PHYSICS + "RunValid"), () -> frame.output("Simulation/Physics/FirstFault"));
      var actual =
          frame.data().get("RealOutputs/Simulation/GroundTruth3d", Pose3d.struct, Pose3d.ZERO);
      var pose = truth(frame);
      assertEquals(pose, actual.toPose2d(), "三维机身原点投影不一致");
      assertTrue(
          Double.isFinite(
              actual.getZ() + actual.getRotation().getX() + actual.getRotation().getY()));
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
            "沿北线通过",
            f -> Math.abs(truth(f).getX() - 12.95) < .04 && Math.abs(truth(f).getY() - 5.80) < .06);
    int after = find(frames, on, "越过末柱", f -> truth(f).getX() > 14.25);
    double friction = frames.getFirst().number(PHYSICS + "Friction");
    double wear = WorldOptions.read(Exercise.NORTH).tires().wearMm() / 1000;
    for (var f : frames) {
      var p = f.data().get("RealOutputs/Simulation/GroundTruth3d", Pose3d.struct, Pose3d.ZERO);
      assertEquals(15, f.integer(PHYSICS + "GroundedMask"));
      // 法向接触有微小压缩，起步和刹车时四轮载荷也不同。检查实际轮载和牵引上限之比。
      assertEquals(-wear, p.getZ(), .001);
      assertEquals(0, p.getRotation().getX(), Math.toRadians(.5));
      assertEquals(0, p.getRotation().getY(), Math.toRadians(.5));
      assertEquals(0, f.numbers(PHYSICS + "BodyContactTimes").length, "车身蹭坡");
    }
    for (int sample : List.of(before, on, after)) {
      var actual = frames.get(sample).numbers(PHYSICS + "GripLimitNewtons");
      var load = frames.get(sample).numbers(PHYSICS + "NormalNewtons");
      assertEquals(4, actual.length);
      assertEquals(4, load.length);
      for (int i = 0; i < 4; i++) {
        assertTrue(load[i] > 0);
        assertEquals(friction * load[i], actual[i], .01);
      }
    }
    var last = frames.getLast();
    assertEquals(0, last.integer(ARENA + "ContactCount"));
    assertTrue(last.modelSpeed() < .1);
    System.out.printf("北侧三个截面每轮牵引上限与轮载之比均为 %.2f%n", friction);
  }

  public static void obstacle(SimLog run) {
    var frames = run.active();
    var last = frames.getLast();
    System.out.printf(
        "绕柱，接触 %d 次，终点 %s，%s%n",
        last.integer(ARENA + "ContactCount"),
        truth(last),
        last.summary("Auto/Result", "Auto/Reason"));
    CourseChecks.reference(run, "obstacle", "standard");
    AutoChecks.finish(run, "practice-obstacle");
    assertEquals(0, last.integer(ARENA + "ContactCount"));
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

  public static void returnedToStart(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var frames = run.active();
    var end = truth(frames.getLast());
    assertTrue(truth(frames.getFirst()).getX() > 2.04, "开始驾驶前已被搬回原处");
    assertTrue(frames.stream().anyMatch(f -> f.number("Driver/Forward") < -.1), "没有倒车操作");
    var previous = frames.getFirst();
    for (var f : frames) {
      assertTrue(
          truth(f).getTranslation().getDistance(truth(previous).getTranslation()) < .10, "回程发生跳变");
      previous = f;
    }
    assertEquals(0, Math.hypot(end.getX() - 2, end.getY() - 2), .03, "未开回原处");
    assertEquals(0, end.getRotation().getDegrees(), 1.5);
    assertTrue(frames.getLast().modelSpeed() < .1);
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
    String condition = first.output("Simulation/Run/Condition");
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
    }
    if (radius < config.wheelRadiusMeters())
      checkWear(frames.subList(launch, frames.size()), config.wheelRadiusMeters(), radius, wheel);
  }

  private static void checkWear(
      List<Frame> frames, double nominalRadius, double radius, double wheel) {
    // 编码器仍按标称半径换算。与同一段轴角对应的实际轮程比较，不能把制动打滑算成轮径变化。
    double encoded = encoderDistance(frames.getLast()) - encoderDistance(frames.getFirst());
    assertEquals(nominalRadius / radius, encoded / wheel, .01, "编码器与轮角换算不符");

    // 另用车身实移独立复核，仅累计相邻两帧都在向前滚动、四轮滑速都很小的区间。
    double rolling = 0;
    double travel = 0;
    Frame previous = null;
    for (var frame : frames) {
      if (frame.modelSpeed() < 2
          || Arrays.stream(frame.numbers(PHYSICS + "Slip")).anyMatch(v -> Math.abs(v) > .01)) {
        previous = null;
        continue;
      }
      if (previous != null) {
        rolling += wheelDistance(frame, previous, nominalRadius);
        travel += truth(frame).getX() - truth(previous).getX();
      }
      previous = frame;
    }
    assertTrue(travel > .1, "缺少低滑速行程");
    System.out.printf("编码距离 %.4f m，低滑速名义轮程 %.4f m，实移 %.4f m%n", encoded, rolling, travel);
    assertEquals(nominalRadius / radius, rolling / travel, .01, "低滑速轮程与实移不符");
  }

  private static double encoderDistance(Frame frame) {
    var positions =
        frame
            .data()
            .get(
                "Drive/State/ModulePositions",
                SwerveModulePosition.struct,
                new SwerveModulePosition[0]);
    assertEquals(4, positions.length);
    return Arrays.stream(positions).mapToDouble(p -> p.distance).average().orElseThrow();
  }

  private static double wheelDistance(Frame frame, Frame first, double radius) {
    var start = first.numbers(PHYSICS + "WheelAngle");
    var end = frame.numbers(PHYSICS + "WheelAngle");
    double distance = 0;
    for (int i = 0; i < 4; i++) distance += (end[i] - start[i]) * radius;
    return distance / 4;
  }

  public static void contact(SimLog run) {
    var options = WorldOptions.read(Exercise.CONTACT);
    if (options.condition().equals("nominal")) contact(run, "Island", 7.45);
    else DefenseChecks.side(run, options);
  }

  private static void fieldEvidence(SimLog run, WorldOptions options) {
    var first = run.active().getFirst();
    var season = Season.forWorld(options.world());
    var field = season.layout().loadField();
    var boundary = first.data().get(ARENA + "Boundary", Translation2d.struct, new Translation2d[0]);
    assertEquals(5, boundary.length);
    assertEquals(field.getFieldLength(), boundary[2].getX());
    assertEquals(field.getFieldWidth(), boundary[2].getY());
    var tags = first.data().get(ARENA + "Tags", Pose3d.struct, new Pose3d[0]);
    assertEquals(field.getTags().size(), tags.length);
    assertArrayEquals(
        field.getTags().stream().mapToInt(t -> t.getID()).toArray(),
        first.data().get(ARENA + "TagIds", new int[0]));
    assertArrayEquals(field.getTags().stream().map(t -> t.getPose()).toArray(Pose3d[]::new), tags);
    for (var f : run.active()) {
      assertEquals(4, f.numbers("RealOutputs/Simulation/Physics/GripUsage").length);
    }
    System.out.printf(
        "场地 %s，%.3f × %.3f m，%d 张标签，合法起点 (%.3f,%.3f)%n",
        season.name(),
        boundary[2].getX(),
        boundary[2].getY(),
        tags.length,
        truth(first).getX(),
        truth(first).getY());
  }

  public static void passage(SimLog run) {
    var options = WorldOptions.read(Exercise.PASSAGE);
    fieldEvidence(run, options);
    run.checkMode("TELEOPERATED", "Teleop");
    var first = run.active().getFirst();
    var last = run.active().getLast();
    double line =
        switch (Season.forWorld(options.world())) {
          case CRESCENDO -> 6.50;
          case REEFSCAPE -> 10.00;
          case REBUILT -> 5.85;
        };
    assertTrue(truth(last).getX() > line, "未穿过出口");
    assertTrue(last.modelSpeed() < .10, "出口未停车");
    assertEquals(0, last.integer(ARENA + "ContactCount"), "开口被封闭");
    for (var f : run.active()) assertEquals(truth(first).getY(), truth(f).getY(), .10);
    System.out.printf(
        "开口 x %.3f → %.3f，y %.3f，零接触%n",
        truth(first).getX(), truth(last).getX(), truth(last).getY());
  }

  public static void field(SimLog run) {
    var options = WorldOptions.read(Exercise.FIELD);
    if (!options.world().equals("practice")) {
      fieldEvidence(run, options);
      // 端墙到最近接触面，扣掉本车半长。此处保留图纸换算值独立复核。
      switch (Season.forWorld(options.world())) {
        case CRESCENDO -> contact(run, "BlueStage0", 2.765);
        case REEFSCAPE -> contact(run, "BlueReef", 3.2076);
        case REBUILT -> contact(run, "BlueHub", 3.5787);
      }
      return;
    }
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
  }

  public static void contact(SimLog run, String id, double bound) {
    run.checkMode("TELEOPERATED", "Teleop");
    var frames = run.active();
    int contact = hit(frames, id);
    int retreat = find(frames, contact, "倒车", f -> f.number("Driver/Forward") < -.25);
    int clear = find(frames, retreat, "已退离", f -> truth(f).getX() < bound - .25);
    double reach = frames.stream().mapToDouble(f -> truth(f).getX()).max().orElseThrow();
    assertEquals(bound, reach, .025, "接触位置和图纸不符");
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
        reach,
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
