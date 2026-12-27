// 用同样的手柄输入比较前进、后退和停稳时的融合误差。
// 行驶窗口取实际输入边沿与最后一次停稳，静止段用物理起停位置核对漂移。
package frc.robot.vision;

import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.drive.ArenaChecks;
import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.support.SimLog;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;

public final class VisionChecks {
  private VisionChecks() {}

  public static void driving(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var options = WorldOptions.read(Exercise.VISION);
    var active = run.active();

    assertEquals("NORMAL", active.getFirst().output("RobotState/Power/Profile"), "起步保护档不一致");
    var last = active.getLast();
    int forward = find(active, 0, "前进", f -> f.number("Driver/Forward") > .4);
    int coast = find(active, forward, "回中", f -> Math.abs(f.number("Driver/Forward")) < .01);
    int reverse = find(active, coast, "后退", f -> f.number("Driver/Forward") < -.4);
    int brake = find(active, reverse, "再次回中", f -> Math.abs(f.number("Driver/Forward")) < .01);
    int stopped = find(active, brake, "实测停车", f -> f.modelSpeed() < .05);
    var turn = ArenaChecks.truth(active.get(reverse));
    var endpoint = ArenaChecks.truth(active.get(stopped));
    double out = turn.getX() - ArenaChecks.truth(active.get(forward)).getX();
    double back = turn.getX() - endpoint.getX();

    assertTrue(out > .5 && back > .5, "双向行程不足");
    assertTrue(active.get(reverse).modelSpeed() < .10);
    assertTrue(last.time() - active.get(stopped).time() > .4);
    assertTrue(
        active.subList(forward, coast).stream()
            .anyMatch(f -> f.velocity("RealOutputs/Simulation/TrueVelocity").vx > .5));
    assertTrue(
        active.subList(reverse, brake).stream()
            .anyMatch(f -> f.velocity("RealOutputs/Simulation/TrueVelocity").vx < -.5));
    var translation = new ArrayList<Double>();
    var angles = new ArrayList<Double>();
    double wrong = 0, unhealthy = 0, limited = 0, precise = 0;
    double worstParked = 0, worstAngle = 0;

    for (int i = 0; i < active.size(); i++) {
      var frame = active.get(i);
      var truth = ArenaChecks.truth(frame);
      var pose = frame.pose("RobotState/Pose/FusedPose");
      double dt = 0;

      if (i + 1 < active.size()) {
        dt = active.get(i + 1).time() - frame.time();
      }

      assertTrue(dt >= 0 && dt < .2);
      double error = distance(truth, pose);

      // 只把系统仍允许精确对位、但位置误差已超过 10 cm 的时段计为错误许可。
      if (frame.flag("RealOutputs/RobotState/Pose/Precise")) {
        precise += dt;

        if (error > .10) {
          wrong += dt;
        }
      }

      if (!frame.flag("RealOutputs/RobotState/Pose/Healthy")) {
        unhealthy += dt;
      }

      if (!frame.output("RobotState/Power/Profile").equals("NORMAL")) {
        limited += dt;
      }

      assertNull(frame.data().get("RealOutputs/Drive/PoseReset"));
      assertEquals(0, frame.integer("RealOutputs/Simulation/Arena/ContactCount"));

      if (i < forward) {
        continue;
      }

      if (i < stopped) {
        translation.add(error);
        angles.add(angle(truth, pose));
      } else {
        assertTrue(frame.modelSpeed() < .10);
        worstParked = Math.max(worstParked, distance(truth, endpoint));
        worstAngle = Math.max(worstAngle, angle(truth, endpoint));
      }
    }

    var finalPose = ArenaChecks.truth(last);
    System.out.printf(
        "机位 %s %s %d，前进 %.4f m 后退 %.4f m，活动 %.5f s，沿途 P95 %.6f m / %.5f deg，停车漂移 %.6f m / %.5f deg，停车最大 %.6f m / %.5f deg，精定位 %.5f s，错误许可 %.5f s，失效 %.5f s，限流 %.5f s%n",
        VisionConfig.combatA().cameras().getFirst().noise().xyBaseMeters(),
        options.condition(),
        options.seed(),
        out,
        back,
        last.time() - active.getFirst().time(),
        p95(translation),
        p95(angles),
        distance(finalPose, endpoint),
        angle(finalPose, endpoint),
        worstParked,
        worstAngle,
        precise,
        wrong,
        unhealthy,
        limited);
    OpticsChecks.check(run, options);
    assertTrue(worstParked < .03);
    assertTrue(worstAngle < 1.5);
    assertTrue(precise > 0);
    assertEquals(0, wrong);
    assertEquals(0, unhealthy);
  }

  private static double distance(Pose2d a, Pose2d b) {
    return a.getTranslation().getDistance(b.getTranslation());
  }

  private static double angle(Pose2d a, Pose2d b) {
    return Math.abs(a.getRotation().minus(b.getRotation()).getDegrees());
  }

  private static double p95(List<Double> data) {
    assertFalse(data.isEmpty());
    Collections.sort(data);
    return data.get((int) Math.ceil(.95 * data.size()) - 1);
  }
}
