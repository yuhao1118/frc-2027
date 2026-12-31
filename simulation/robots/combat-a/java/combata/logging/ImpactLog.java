// 只记录固定碰撞试验车在当前物理步的真实状态、驱动请求和独立供电。
// 单车启动时由 FieldLog 清空显示图层，不创建测试车和电池。
package combata.logging;

import combata.impact.ImpactCar.Frame;
import combata.world.PhysicsLoop.Sample;
import layout.ArenaLayout;
import org.frcsim.swerve.ChassisSpec;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;

final class ImpactLog {
  private ImpactLog() {}

  private static final String KEY = "Simulation/ImpactCar/";

  static void record(ChassisSpec chassis, Frame frame, Pose3d pose) {
    var velocity = frame.car().fieldVelocity();

    Logger.recordOutput(KEY + "Pose", new Pose2d[] {pose.toPose2d()});
    Logger.recordOutput(KEY + "Pose3d", new Pose3d[] {pose});
    Logger.recordOutput(
        KEY + "Bumper",
        ArenaLayout.outline(
            chassis.bumper().length(), chassis.bumper().width(), Sample.bumperPose(frame.car())));
    Logger.recordOutput(KEY + "MassKg", chassis.massKg());
    Logger.recordOutput(KEY + "Radius", chassis.wheelDynamics().radius());
    Logger.recordOutput(KEY + "Friction", chassis.wheelDynamics().friction());
    Logger.recordOutput(KEY + "ElapsedSeconds", frame.elapsedSeconds());
    Logger.recordOutput(KEY + "Request", frame.request());
    Logger.recordOutput(KEY + "Speed", Math.hypot(velocity.vx(), velocity.vy()));
    Logger.recordOutput(KEY + "AccelerationRequest", frame.acceleration());
    Logger.recordOutput(KEY + "TorqueNm", frame.wheelTorqueNm());
    double grip = 0;

    for (var wheel : frame.car().wheels()) {
      grip = Math.max(grip, wheel.utilization());
    }

    Logger.recordOutput(KEY + "Grip", grip);
    Logger.recordOutput(KEY + "Volts", frame.supply().volts());
    Logger.recordOutput(KEY + "Amps", frame.supply().amps());
    Logger.recordOutput(KEY + "AmpHours", frame.supply().ampHours());
  }
}
