// 底盘命令共用驾驶输入整形、稳定计时和可取消的等路过程。
// 简单的底盘动作由 Drive 的工厂提供，有状态的命令仍是独立类。
package frc.robot.commands.drive;

import static frc.robot.pathplanning.execution.ExecutionLog.recordExit;

import frc.robot.controls.DriverControls;
import frc.robot.controls.DriverControls.DriveRequest;
import frc.robot.pathplanning.planner.RoutePlanner;
import frc.robot.pathplanning.planner.RoutePlanner.Ready;
import frc.robot.pathplanning.planner.RoutePlanner.Signal;
import frc.robot.pathplanning.planner.TrajectorySegment;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig.DriveModel;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Coroutine;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;

/** 集中处理驾驶输入、坐标转换和辅助命令的速度限制。 */
public final class DriveCommands {
  static final double ALIGN_TIMEOUT_SECONDS = 5;
  static final double STABLE_SECONDS = .15;

  private DriveCommands() {}

  static boolean canNavigate(PoseState state, BooleanSupplier permitted) {
    return !RobotState.isEStopped() && state.precise() && permitted.getAsBoolean();
  }

  // 搜索在后台运行。每次恢复先查接管、定位和时限，再用本拍输入建轨。
  static TrajectorySegment awaitRoute(
      Coroutine cycle,
      Drive drive,
      PoseState state,
      RoutePlanner planner,
      BooleanSupplier canContinue) {
    while (true) {
      drive.stop();
      cycle.yield();

      if (!canContinue.getAsBoolean()) {
        return null;
      }

      var result = planner.poll(state.getPose(), state.getVelocity());

      if (result instanceof Ready(var route)) {
        return route;
      }
      if (result == Signal.FAILED) {
        recordExit("FAULT");
        return null;
      }
    }
  }

  // 直接对位用平面距离与速率，沿线驾驶只比较横向分量。
  static boolean withinTolerance(double distance, double angle, double speed, double omega) {
    return distance <= .05
        && Math.abs(angle) <= Math.toRadians(2)
        && speed <= .10
        && Math.abs(omega) <= .15;
  }

  // 接管检查保留原始摇杆幅度，不用死区、平方或慢速后的速度判断意图。
  static boolean lateralOverride(DriveRequest input, Rotation2d axis) {
    double norm = Math.max(1, Math.hypot(input.forward(), input.left()));
    var raw = new ChassisVelocities(input.forward() / norm, input.left() / norm, 0);
    double lateral = raw.toRobotRelative(axis.minus(input.forwardDirection())).vy;

    return DriverControls.manualOverride(input.turn(), lateral);
  }

  static double stableSince(boolean within, double since, double now) {
    if (!within) {
      return Double.NaN;
    }
    if (Double.isNaN(since)) {
      return now;
    }

    return since;
  }

  /** 按机器人限制整形驾驶输入，并转换驾驶员参考坐标。 */
  public static ChassisVelocities robotRelative(
      DriveRequest r, DriveModel model, Rotation2d heading) {
    // 死区和平方曲线只作用于摇杆合量。两轴共用同一个缩放比例，斜推时方向才不会偏。
    double magnitude = Math.hypot(r.forward(), r.left());
    double shaped = MathUtil.applyDeadband(Math.min(magnitude, 1), .08);
    double speedScale = r.slow() ? .25 : 1;
    double speed = shaped * shaped * model.maxVelocity() * speedScale;

    double vx = 0;
    double vy = 0;

    if (magnitude > 0) {
      vx = r.forward() / magnitude * speed;
      vy = r.left() / magnitude * speed;
    }

    double turn = MathUtil.applyDeadband(Math.clamp(r.turn(), -1, 1), .08);
    var velocity =
        new ChassisVelocities(
            vx, vy, Math.copySign(turn * turn, turn) * model.maxOmega() * speedScale);
    return velocity.toRobotRelative(heading.minus(r.forwardDirection()));
  }
}
