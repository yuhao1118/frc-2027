// 逐个重放本次源日志的原始物理子步。重算过程不读取在线裁判的进度、融合估计或控制过门状态。
// 每个子步和每批最后的位姿分别与接触掩码、独立真值核对，检查时序与证据完整性。
package frc.robot.course;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.sim.ArenaModel;
import frc.robot.support.SimLog;
import java.util.ArrayList;
import java.util.List;
import org.frcsim.course.Course;
import org.frcsim.course.Frame;
import org.frcsim.course.Lap;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

record CourseTrace(Lap lap, List<Frame> samples, int[] progress) {
  private static final String KEY = "RealOutputs/Simulation/Course/";

  static CourseTrace read(SimLog run, Course course, boolean automatic) {
    var first = run.active().getFirst();
    var pose = first.pose("Simulation/GroundTruth");
    var vel =
        first.velocity("RealOutputs/Simulation/TrueVelocity").toFieldRelative(pose.getRotation());
    var start = frame(first.number("RealOutputs/Simulation/Physics/Time"), pose, vel);
    var lap = new Lap(course, .9, .9, start, automatic);
    var samples = new ArrayList<Frame>();
    samples.add(start);
    var progress = new int[run.active().size()];
    double time = start.time();
    assertEquals(time, first.number(KEY + "StartTime"));
    assertEquals(automatic, first.flag(KEY + "Automatic"));
    for (int i = 1; i < run.active().size(); i++) {
      var log = run.active().get(i);
      var times = log.numbers(KEY + "Times");
      var poses = log.data().get(KEY + "Poses", Pose2d.struct, new Pose2d[0]);
      var speeds =
          log.data().get(KEY + "FieldSpeeds", ChassisVelocities.struct, new ChassisVelocities[0]);
      int[] masks = log.data().get(KEY + "TouchMask", new int[0]);
      assertEquals(log.integer("RealOutputs/Simulation/Physics/Steps"), times.length);
      assertEquals(times.length, poses.length);
      assertEquals(times.length, speeds.length);
      assertEquals(times.length, masks.length);
      for (int j = 0; j < times.length; j++) {
        assertEquals(time + ArenaModel.STEP, times[j], 1e-8, "原始子步不连续");
        time = times[j];
        var p = frame(time, poses[j], speeds[j]);
        samples.add(p);
        lap.observe(p);
        assertEquals(lap.footprint().observedCones(), masks[j], "触桩复算");
      }
      assertEquals(time, log.number("RealOutputs/Simulation/Physics/Time"));
      var truth = log.pose("Simulation/GroundTruth");
      assertEquals(truth.getX(), samples.getLast().x(), 1e-8);
      assertEquals(truth.getY(), samples.getLast().y(), 1e-8);
      assertEquals(
          0, Frame.angle(truth.getRotation().getRadians() - samples.getLast().yaw()), 1e-8);
      progress[i] = lap.passed();
      assertEquals(lap.passed(), log.integer(KEY + "Passed"));
      assertEquals(lap.footprint().touches(), log.integer(KEY + "Touches"));
    }
    lap.end();
    var after = run.after().getFirst();
    assertEquals(lap.score(), after.number(KEY + "GeometryScore"), 1e-7);
    assertEquals(lap.penalty(), after.number(KEY + "PenaltySeconds"));
    assertEquals(lap.finishSeconds(), after.number(KEY + "LineSeconds"), 1e-7);
    assertEquals(lap.stoppedSeconds(), after.number(KEY + "ParkedSeconds"), 1e-7);
    assertArrayEquals(
        lap.splits().stream().mapToDouble(s -> lap.elapsed(s.at())).toArray(),
        after.numbers(KEY + "GateTimes"),
        1e-7);
    assertArrayEquals(
        lap.splits().stream().mapToDouble(Lap.Split::headingError).toArray(),
        after.numbers(KEY + "HeadingErrors"),
        1e-7);
    assertArrayEquals(lap.turns(), after.data().get(KEY + "Turns", new int[0]));
    String reason = "";
    if (lap.failure() != null) reason = lap.failure().reason();
    assertEquals(reason, after.output("Simulation/Course/Failure"));
    System.out.printf(
        "独立复算 %d 步，过门 %d/%d，首次错误 %s @ %.3f s，冲线 %.4f s，停稳 %.4f s，罚时 %.1f s，几何分 %.4f s，桩净空 %.4f m，边界 %.4f m%n",
        samples.size() - 1,
        lap.passed(),
        course.gates().size(),
        reason,
        after.number(KEY + "FailureSeconds"),
        lap.finishSeconds(),
        lap.stoppedSeconds(),
        lap.penalty(),
        lap.score(),
        lap.footprint().clearance(),
        lap.footprint().boundary());
    for (var split : lap.splits()) {
      System.out.printf(
          "  %s %s %.4f s，偏角 %.2f°，车心 (%.3f,%.3f)%n",
          split.gate().point(),
          split.gate().direction(),
          lap.elapsed(split.at()),
          Math.toDegrees(split.headingError()),
          split.at().x(),
          split.at().y());
    }
    return new CourseTrace(lap, List.copyOf(samples), progress);
  }

  private static Frame frame(double time, Pose2d pose, ChassisVelocities velocity) {
    return new Frame(
        time,
        pose.getX(),
        pose.getY(),
        pose.getRotation().getRadians(),
        velocity.vx,
        velocity.vy,
        velocity.omega);
  }
}
