// 验证过点门控跟随的进度卡住、提前窗口放行、settle 持稳与纠偏超时。
// 纯算法测试：程序化构造轨迹与事件，注入位姿/速度流，断言状态机。
package frc.robot.pathplanning;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.EventMarker;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.pathplanning.GatedTrajectoryFollower.GateConfig;
import frc.robot.pathplanning.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tolerance;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tuning;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class GatedTrajectoryFollowerTest {
  private static final double DT = 0.02;

  // 测试调参与容差：增益取 spec 示例，提前窗口与超时与 TrajectoryConstants 一致。
  private static final Tuning TUNING = new Tuning(3.5, 3.5, 3, 3, 10, 0.30, 2.0, 0.5);
  private static final GateConfig CONFIG =
      new GateConfig(
          List.of(Tolerance.pass(0.10)),
          List.of(),
          Tolerance.pass(0.10),
          Tolerance.settle(0.03, Math.toRadians(1.5), 0.10, 0.12, 0.10));

  // 直线轨迹 (2,2)→(5,2)，五次时间律起止零速；事件由调用方提供。
  private static Trajectory<SwerveSample> straightLine(double duration, List<EventMarker> events) {
    var samples = new ArrayList<SwerveSample>();
    int intervals = (int) Math.round(duration / 0.01);
    for (int i = 0; i <= intervals; i++) {
      double t = i * 0.01;
      double z = t / duration;
      double u = 10 * z * z * z - 15 * z * z * z * z + 6 * z * z * z * z * z;
      double dudt = (30 * z * z - 60 * z * z * z + 30 * z * z * z * z) / duration;
      samples.add(
          new SwerveSample(
              t, 2 + 3 * u, 2, 0, 3 * dudt, 0, 0, 0, 0, 0, new double[4], new double[4]));
    }
    return new Trajectory<>("test", samples, List.of(0), events);
  }

  private static Pose2d pose(double x, double y) {
    return new Pose2d(x, y, new Rotation2d());
  }

  private static GatedTrajectoryFollower follower(Trajectory<SwerveSample> trajectory) {
    return new GatedTrajectoryFollower(trajectory, CONFIG, TUNING);
  }

  @Test
  void phaseClampsAtUnpassedGate() {
    // 中点 pass 在 t=2.0 处 (3.5,2)；车停在 (2,2) 不进容差，phase 应卡在 2.0。
    var trajectory = straightLine(4, List.of(new EventMarker(2.0, "pass")));
    var f = follower(trajectory);
    var stuck = pose(2, 2);
    var still = new ChassisVelocities();
    GatedTrajectoryFollower.Result res = null;
    for (int i = 0; i < 150; i++) {
      res = f.step((i + 1) * DT, stuck, still);
    }
    assertEquals(Status.RUNNING, res.status());
    assertEquals(0, res.gateIndex());
    assertTrue(res.clamped());
    assertEquals(2.0, res.phaseSeconds(), 1e-3);
  }

  @Test
  void passReleasesOnlyInsideAdvanceWindow() {
    // 车一直在门位姿 (3.5,2)，但未进提前窗口（phase<1.7）不放行；进入窗口才放行。
    var trajectory = straightLine(4, List.of(new EventMarker(2.0, "pass")));
    var f = follower(trajectory);
    var atGate = pose(3.5, 2);
    var still = new ChassisVelocities();
    GatedTrajectoryFollower.Result res = null;
    for (int i = 0; i < 80; i++) {
      res = f.step((i + 1) * DT, atGate, still);
    }
    // now=1.60，phase=1.60 < 1.70 窗口未开，不放行。
    assertEquals(0, res.gateIndex(), "should not pass before advance window");
    // 继续推进，进入窗口即放行；放行那一步 phase 对齐到门时间。
    int passStep = -1;
    for (int i = 80; i < 200; i++) {
      res = f.step((i + 1) * DT, atGate, still);
      if (res.gateIndex() == 1) {
        passStep = i;
        break;
      }
    }
    assertTrue(passStep >= 0, "should pass inside advance window");
    assertEquals(2.0, res.phaseSeconds(), 1e-3);
    // 放生发生在窗口打开之后（now>=1.70）。
    assertTrue((passStep + 1) * DT >= 1.70 - 1e-9);
  }

  @Test
  void settleRejectsHighSpeedThenSucceedsWhenStable() {
    // 无标记轨迹，末端自动补 settle 在 t=4.0 (5,2)。高速掠过不放行，减速持稳后成功。
    var trajectory = straightLine(4, List.of());
    var f = follower(trajectory);
    var atEnd = pose(5, 2);
    var fast = new ChassisVelocities(2, 0, 0);
    GatedTrajectoryFollower.Result res = null;
    for (int i = 0; i < 200; i++) {
      res = f.step((i + 1) * DT, atEnd, fast);
    }
    // now=4.0，卡在末端 settle；速度超限不放行。
    assertEquals(Status.RUNNING, res.status());
    assertEquals(0, res.gateIndex());
    var slow = new ChassisVelocities(0.05, 0, 0);
    for (int i = 200; i < 210; i++) {
      res = f.step((i + 1) * DT, atEnd, slow);
    }
    // 持稳满 0.10 s 后放行，末端 settle 通过即成功并输出零速度。
    assertEquals(Status.SUCCESS, res.status());
    assertEquals(0, res.fieldRelativeVelocity().vx, 1e-9);
    assertEquals(0, res.fieldRelativeVelocity().vy, 1e-9);
    assertEquals(0, res.fieldRelativeVelocity().omega, 1e-9);
  }

  @Test
  void passGateKeepsFeedforwardWhileClamped() {
    // pass 门卡住时不清零前馈：命令 vx 含轨迹过点速度（约 1.4），而非只剩 PID（约 0.53）。
    var trajectory = straightLine(4, List.of(new EventMarker(2.0, "pass")));
    var f = follower(trajectory);
    var justOutside = pose(3.35, 2); // 距门 (3.5,2) 0.15 m，在 0.10 容差外，保持卡住
    var still = new ChassisVelocities();
    GatedTrajectoryFollower.Result res = null;
    for (int i = 0; i < 125; i++) { // 到 t=2.5，卡住已 25 周期，命令已稳态
      res = f.step((i + 1) * DT, justOutside, still);
    }
    assertTrue(res.clamped(), "should be clamped at the pass gate");
    assertEquals(Status.RUNNING, res.status());
    assertTrue(
        res.fieldRelativeVelocity().vx > 1.2,
        "feedforward should remain while clamped at a pass gate");
  }

  @Test
  void unreachableGateTimesOut() {
    // pass 在 t=2.0 (3.5,2)，车停在 (2,2) 永不进容差；纠偏超时返回失败。
    var trajectory = straightLine(4, List.of(new EventMarker(2.0, "pass")));
    var f = follower(trajectory);
    var stuck = pose(2, 2);
    var still = new ChassisVelocities();
    GatedTrajectoryFollower.Result res = null;
    for (int i = 0; i < 202; i++) {
      res = f.step((i + 1) * DT, stuck, still);
    }
    // 卡住从 t=2.0 起计，2.0 s 后超时（now≈4.04）。
    assertEquals(Status.TIMEOUT, res.status());
    assertEquals(0, res.gateIndex());
  }
}
