// 驾驶动作只由 ArenaScenario 发送。这里从本次日志判读直坡、单侧上坡和北侧两条线。
// 分别记录腾空、支撑、回平、停车与定位许可，两条路线直接看车辆位置。
package frc.robot.drive;

import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import practice.Obstacles;
import practice.Practice;

public final class RampChecks {
  private static final String KEY = "RealOutputs/Simulation/Physics/";

  private RampChecks() {}

  public static void verify(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var options = WorldOptions.read(Exercise.RAMP);
    var condition = options.condition();
    var frames = new ArrayList<>(run.active());

    if (condition.equals("disable")) {
      var before = frames.getLast();

      for (var f : run.after()) {
        assertTrue(f.flag(KEY + "RunValid") && f.flag("RealOutputs/Simulation/Battery/RunValid"));
        assertEquals(before.number(KEY + "DroppedSeconds"), f.number(KEY + "DroppedSeconds"));
        assertEquals(before.integer(KEY + "Overflow"), f.integer(KEY + "Overflow"));
        frames.add(f);
      }
    }

    var steps = RampStep.read(frames);
    assertEquals(
        0,
        options
            .initialPose()
            .getTranslation()
            .getDistance(steps.getFirst().pose().toPose2d().getTranslation()),
        .003,
        "摆位不符");
    System.out.printf(
        "过坡 %s，%d 步，梁底 %.2f mm%n", condition, steps.size(), options.frameClearanceMm());
    cameras(frames, condition);
    diagnostics(steps, frames);
    FlightChecks.verify(steps, run, condition);

    switch (condition) {
      case "clearance" -> ClearanceChecks.verify(steps);
      case "around", "over" -> route(frames, steps, condition.equals("over"));
      case "slow", "reverse", "fast", "edge", "push" -> crossing(steps, condition);
      case "brake", "disable" -> assertTrue(steps.getLast().supported(), "落地未承重");
      default -> fail("未知过坡动作 " + condition);
    }

    if (!condition.equals("disable")
        && !condition.equals("brake")
        && !condition.equals("clearance")) {
      stop(frames);
    }
  }

  public static void restart(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var first = run.active().getFirst();
    assertTrue(first.pose("Simulation/GroundTruth").getX() < -1.741, "重启时退回初始位置");
    RampStep.read(run.active());
  }

  private static void crossing(List<RampStep> steps, String condition) {
    int first = 0;

    while (first < steps.size() && steps.get(first).rampWheels() == 0) {
      first++;
    }

    assertTrue(first > 0 && first < steps.size(), "未驶上坡面");
    var entry = steps.get(first);
    boolean reverse = condition.equals("reverse");

    // 从最低位起依次是左前、右前、左后、右后。前轴掩码为 3，后轴为 12，右侧两轮为 10。
    int axis = 3;

    if (reverse) {
      axis = 12;
    }

    assertEquals(0, entry.rampWheels() & ~axis, "未由靠坡的一轴先上");
    double speed = steps.get(first - 1).velocity().getX();
    System.out.printf(
        "入坡 t=%.4f s，vx=%.3f m/s，先上坡的轮掩码 %d%n", entry.time(), speed, entry.rampWheels());

    if (condition.equals("edge")) {
      assertEquals(1, entry.rampWheels());
      assertTrue(steps.stream().anyMatch(s -> s.roll() > 3 && s.mask() != 15));
      assertTrue(steps.stream().noneMatch(s -> (s.rampWheels() & 10) != 0), "右轮离开平路");
    } else if (!condition.equals("fast") && !condition.equals("push")) {
      double direction = 1;

      if (reverse) {
        direction = -1;
      }

      assertTrue(-speed * direction > .5 && -speed * direction < 1.3);
      int i = first;

      while (i < steps.size() && steps.get(i).pitch() * direction >= -5) {
        i++;
      }

      while (i < steps.size() && steps.get(i).pitch() * direction <= 5) {
        i++;
      }

      assertTrue(i < steps.size(), "未按行驶方向先抬起前进侧再落下");
    }

    var bump = Obstacles.BUMP;
    double lastSupport = entry.time();
    int recovery = 0;

    for (var s : steps) {
      if (s.mask() != 15) {
        lastSupport = s.time() + RampStep.STEP;
      }

      double x = bump.x() - s.center().getX();

      if (reverse) {
        x = -x;
      }

      if (x > bump.length() / 2 && s.level()) {
        recovery++;
      } else {
        recovery = 0;
      }

      if (recovery * RampStep.STEP >= .20) {
        System.out.printf("四轮恢复 %.4f s，回平确认 %.4f s%n", lastSupport, s.time());
        var end = steps.getLast();
        assertTrue(
            end.level() && Math.abs(end.center().getX() - bump.x()) > bump.length() / 2 + .45);

        return;
      }
    }

    fail("未完整过坡并回平");
  }

  private static void route(List<Frame> frames, List<RampStep> steps, boolean over) {
    var last = frames.getLast();
    assertEquals(0, last.integer("RealOutputs/Simulation/Arena/ContactCount"));
    int middle = find(frames, 0, "北绕中央障碍", f -> f.pose("Simulation/GroundTruth").getX() <= .009);
    assertTrue(frames.get(middle).pose("Simulation/GroundTruth").getY() < -1.4285);
    int crest =
        find(
            frames,
            middle,
            "通过坡顶截面",
            f -> f.pose("Simulation/GroundTruth").getX() <= Obstacles.BUMP.x());
    double y = frames.get(crest).pose("Simulation/GroundTruth").getY();

    if (over) {
      assertEquals(Obstacles.BUMP.y(), y, .2);
      assertTrue(steps.stream().anyMatch(s -> s.rampWheels() != 0));
      assertTrue(steps.stream().anyMatch(s -> Math.abs(s.pitch()) > 5));
    } else {
      assertEquals(-1.7785, y, .12);

      for (var s : steps) {
        assertTrue(s.rampWheels() == 0 && s.bodyImpulse() == 0 && s.level());
      }
    }

    var p = last.pose("Simulation/GroundTruth").getTranslation();
    System.out.printf(
        "北绕 y=%.3f m，用时 %.4f s，离框中心 %.3f m%n",
        y, last.time() - frames.getFirst().time(), Math.hypot(p.getX() + 6.941, p.getY() - .0215));
  }

  private static void stop(List<Frame> frames) {
    int start = frames.size();
    double margin = Practice.LENGTH;

    for (int i = frames.size() - 1; i >= 0; i--) {
      var f = frames.get(i);
      double yaw = f.pose("Simulation/GroundTruth").getRotation().getRadians();
      double edge =
          f.data().get(KEY + "MassCenter", Translation3d.struct, Translation3d.ZERO).getX()
              - .45 * (Math.abs(Math.sin(yaw)) + Math.abs(Math.cos(yaw)));
      margin = Math.min(margin, Practice.LENGTH / 2 + edge);

      if (i == start - 1
          && f.modelSpeed() < .1
          && Math.abs(f.velocity("RealOutputs/Simulation/TrueVelocity").omega) < .15) {
        start = i;
      }
    }

    assertTrue(
        start < frames.size()
            && frames.getLast().number(KEY + "Time") - frames.get(start).number(KEY + "Time")
                >= .30,
        "停车不足 0.30 s");
    assertTrue(margin > 0);
    System.out.printf(
        "停车确认 %.4f s，距东墙最近 %.3f m%n", frames.get(start).number(KEY + "Time") + .30, margin);
  }

  private static void cameras(List<Frame> frames, String condition) {
    for (var camera : VisionConfig.combatA().cameras()) {
      String key = "RealOutputs/Simulation/Optics/" + camera.name() + "/";
      var last = frames.getLast();
      var mount = camera.robotToCamera();

      assertEquals(mount, last.data().get(key + "Actual", Transform3d.struct, new Transform3d()));
      assertTrue(last.integer(key + "Sequence") > frames.getFirst().integer(key + "Sequence"));

      // 用本次投影的实际机位反推曝光时的车身，不能只看显示模型有没有抬起。
      boolean raised = false;

      for (var f : frames) {
        var cameraPose = f.data().get(key + "CameraPose3d", Pose3d.struct, Pose3d.ZERO);
        var body = cameraPose.transformBy(mount.inverse());

        if (body.getZ() > .025) {
          raised = true;
        }

        if (condition.equals("around")) {
          assertEquals(0, body.getRotation().getY(), Math.toRadians(.5));
        }
      }

      assertEquals(!condition.equals("around"), raised, camera.name() + " 曝光高度不符");
    }
  }

  private static void diagnostics(List<RampStep> steps, List<Frame> frames) {
    double peakWheel = 0,
        peakAmps = 0,
        minVolts = Double.POSITIVE_INFINITY,
        railGap = Double.POSITIVE_INFINITY;

    // 单标签冷启动的纯里程计可能还以原点为起点，只比相对行程。融合看绝对场地误差。
    var first = frames.getFirst();
    var odoStart = first.pose("RobotState/Pose/OdometryOnly");
    var actualStart = first.pose("Simulation/GroundTruth");
    var prior = first;
    var cameras = VisionConfig.combatA().cameras();
    double peakOdom = 0, peakFused = 0;
    double lost = -1, recovered = -1;
    double[] angles = null;
    double previous = 0;

    for (var f : frames) {
      double t = f.number(KEY + "Time");
      var now = f.numbers(KEY + "WheelAngle");

      for (int i = 0; i < 4; i++) {
        if (angles != null) {
          assertTrue(Math.abs(now[i] - angles[i]) <= 200 * (t - previous) + 1e-6, "轮轴角度跳变");
        }
      }

      angles = now;
      previous = t;

      for (double speed : f.numbers(KEY + "WheelSpeed")) {
        peakWheel = Math.max(peakWheel, Math.abs(speed));
      }

      peakAmps = Math.max(peakAmps, f.number("RealOutputs/Simulation/Battery/TotalAmps"));
      minVolts = Math.min(minVolts, f.number("RealOutputs/Simulation/Battery/ControllerVolts"));
      railGap =
          Math.min(railGap, Arrays.stream(f.numbers(KEY + "BodyGap"), 0, 4).min().orElseThrow());

      // 停用后多标签可以同时重设里程计和融合坐标。决策字段保持到下一帧曝光，只在变更时分段。
      for (var camera : cameras) {
        String decision = "Drive/Vision/" + camera.name() + "/Decision";

        if (f.output(decision).equals("InitialMultiTagSeed")
            && !prior.output(decision).equals(f.output(decision))) {
          odoStart = f.pose("RobotState/Pose/OdometryOnly");
          actualStart = f.pose("Simulation/GroundTruth");
          System.out.printf("视觉重新定位 %.4f s %s，里程另起一段%n", t, camera.name());
          break;
        }
      }

      prior = f;
      var moved = f.pose("RobotState/Pose/OdometryOnly").relativeTo(odoStart);
      var actual = f.pose("Simulation/GroundTruth").relativeTo(actualStart);
      peakOdom = Math.max(peakOdom, moved.getTranslation().getDistance(actual.getTranslation()));
      peakFused = Math.max(peakFused, error(f, "FusedPose"));

      if (!f.flag("RealOutputs/RobotState/Pose/Precise")) {
        lost = t;
        recovered = -1;
      } else if (lost >= 0 && recovered < 0) {
        recovered = t;
      }
    }

    System.out.printf(
        "俯仰 %.2f 至 %.2f°，四梁最小间隙 %.2f mm，峰值 %.1f rad/s、%.1f A，最低 %.2f V%n",
        steps.stream().mapToDouble(RampStep::pitch).min().orElseThrow(),
        steps.stream().mapToDouble(RampStep::pitch).max().orElseThrow(),
        railGap * 1000,
        peakWheel,
        peakAmps,
        minVolts);
    System.out.printf(
        "分段里程/绝对融合峰值偏差 %.3f/%.3f m，最后融合偏差 %.3f m，末次无精度许可/恢复 %.4f/%.4f s（−1 无）%n",
        peakOdom, peakFused, error(frames.getLast(), "FusedPose"), lost, recovered);

    for (var s : steps) {
      if (s.bodyImpulse() > 1e-6 && s.part() >= 0) {
        System.out.printf(
            "车底首触 %s，t=%.4f s，质心 x=%.4f m，面码 %d%n",
            s.frame().strings(KEY + "BodyParts")[s.part()],
            s.time(),
            s.center().getX(),
            s.bodyFaces());
        break;
      }
    }
  }

  private static double error(Frame f, String name) {
    return f.pose("Simulation/GroundTruth")
        .getTranslation()
        .getDistance(f.pose("RobotState/Pose/" + name).getTranslation());
  }
}
