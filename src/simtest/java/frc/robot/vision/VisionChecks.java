// 在同一条生产折返路线上按时钟逐帧比较融合与真值，再交给原自动判据判停。
// 没到位也先打印候选的误差和退出结果，筛参时不能只统计宣布成功的试次。
package frc.robot.vision;

import static org.junit.jupiter.api.Assertions.*;

import combata.world.WorldOptions;
import combata.world.WorldOptions.Exercise;
import frc.robot.auto.AutoChecks;
import frc.robot.drive.ArenaChecks;
import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.support.SimLog;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public final class VisionChecks {
  private VisionChecks() {}

  public static void sprint(SimLog run) {
    var options = WorldOptions.read(Exercise.VISION);
    var active = run.active();
    assertEquals("NORMAL", active.getFirst().output("RobotState/Power/Profile"), "起步保护档不一致");
    var last = active.getLast();
    var endpoint = new Pose2d(2, 1, Rotation2d.ZERO);
    var translation = new ArrayList<Double>();
    var angles = new ArrayList<Double>();
    double wrong = 0, unhealthy = 0, limited = 0, precise = 0;
    double worstParked = 0, worstAngle = 0;
    double end = Double.NaN;
    for (int i = 0; i < active.size(); i++) {
      var frame = active.get(i);
      var truth = ArenaChecks.truth(frame);
      var pose = frame.pose("RobotState/Pose/FusedPose");
      double dt = 0;
      if (i + 1 < active.size()) dt = active.get(i + 1).time() - frame.time();
      assertTrue(dt >= 0 && dt < .2);
      double error = distance(truth, pose);
      if (frame.flag("RealOutputs/RobotState/Pose/Precise")) {
        precise += dt;
        if (error > .10) wrong += dt;
      }
      if (!frame.flag("RealOutputs/RobotState/Pose/Healthy")) unhealthy += dt;
      if (!frame.output("RobotState/Power/Profile").equals("NORMAL")) limited += dt;
      if (frame.event("FollowTrajectory", "FINISH")) end = frame.time();
      if (Double.isNaN(end)) {
        translation.add(error);
        angles.add(angle(truth, pose));
      } else {
        worstParked = Math.max(worstParked, distance(truth, endpoint));
        worstAngle = Math.max(worstAngle, angle(truth, endpoint));
      }
    }
    var finalPose = ArenaChecks.truth(last);
    System.out.printf(
        "候选 %s %s %d，结果 %s %s，活动 %.5f s，沿途 P95 %.6f m / %.5f deg，终点 %.6f m / %.5f deg，停车最大 %.6f m / %.5f deg，精定位 %.5f s，错误许可 %.5f s，失效 %.5f s，限流 %.5f s%n",
        VisionConfig.combatA().cameras().getFirst().noise().xyBaseMeters(),
        options.condition(),
        options.seed(),
        last.output("Auto/Result"),
        last.output("Auto/Reason"),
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
    AutoChecks.finish(run, "course-sprint", endpoint);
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
