// 把真值投影到刚通过和下一道标线之间，避免回环时跳到另一圈。
// 参考来自 ChoreoLib，过门边界来自按标线计分的复算，程序自身的进度只用来比较误差。
package frc.robot.course;

import static org.junit.jupiter.api.Assertions.*;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import java.util.List;
import org.frcsim.course.Course;
import org.frcsim.course.Frame;
import org.frcsim.course.Lap;
import org.wpilib.math.geometry.Pose2d;

final class Tracking {
  record Error(double cross, double delay, double timed) {}

  private final Trajectory<SwerveSample> path;
  private final List<SwerveSample> samples;
  private final double[] gates;
  private final double maxSpeed;

  Tracking(Course course, String name) {
    path = Choreo.<SwerveSample>loadTrajectory(name).orElseThrow();
    assertEquals(name, path.name());
    samples = path.samples();
    var p = samples.getFirst();
    var planned =
        new Lap(course, .90, .90, new Frame(0, p.x, p.y, p.heading, p.vx, p.vy, p.omega), true);
    double peak = 0;
    for (int i = 1; i < samples.size(); i++) {
      p = samples.get(i);
      peak = Math.max(peak, Math.hypot(p.vx, p.vy));
      planned.observe(new Frame(p.t, p.x, p.y, p.heading, p.vx, p.vy, p.omega));
    }
    planned.observe(new Frame(p.t + .31, p.x, p.y, p.heading, 0, 0, 0));
    planned.end();
    assertTrue(
        planned.completed() && planned.penalty() == 0, () -> "参考轨迹不能干净完赛 " + planned.failure());
    maxSpeed = peak;
    gates = planned.splits().stream().mapToDouble(s -> s.at().time()).toArray();
  }

  double peak() {
    return maxSpeed;
  }

  Error error(Pose2d actual, double elapsed, int passed) {
    double from = 0;
    if (passed > 0) from = gates[passed - 1];
    double to = samples.getLast().t;
    if (passed < gates.length) to = gates[passed];
    double best = Double.POSITIVE_INFINITY;
    double lateral = 0;
    double phase = 0;
    for (int i = 1; i < samples.size(); i++) {
      var a = samples.get(i - 1);
      var b = samples.get(i);
      if (b.t < from) continue;
      if (a.t > to) break;
      double dx = b.x - a.x;
      double dy = b.y - a.y;
      double length = dx * dx + dy * dy;
      if (length < 1e-14) continue;
      double x = actual.getX() - a.x;
      double y = actual.getY() - a.y;
      double u =
          Math.clamp(
              (x * dx + y * dy) / length,
              Math.max(0, (from - a.t) / (b.t - a.t)),
              Math.min(1, (to - a.t) / (b.t - a.t)));
      double d = Math.hypot(x - u * dx, y - u * dy);
      if (d < best) {
        best = d;
        // 先按最近线段选位置，再只取法向分量。冲过停车点的纵向距离不能算成横向漂移。
        lateral = Math.abs(x * dy - y * dx) / Math.sqrt(length);
        phase = a.t + u * (b.t - a.t);
      }
    }
    assertTrue(Double.isFinite(best));
    // 参考走原始时间轴。跟随器在门前暂停时，不能拿它暂停后的目标当同时刻参考。
    var timed = path.sampleAt(Math.min(elapsed, samples.getLast().t), false).orElseThrow();
    return new Error(
        lateral, elapsed - phase, Math.hypot(timed.x - actual.getX(), timed.y - actual.getY()));
  }
}
