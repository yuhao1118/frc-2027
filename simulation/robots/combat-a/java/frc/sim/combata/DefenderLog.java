// 从与本车真值同一子步的只读快照发布陪练车。对手电池和受力不写入本车控制或全局电源。
// 观测时间按场内物理秒计，未观测时用 -1 和空点列。
package frc.sim.combata;

import org.frcsim.course.ArenaLayout;
import org.frcsim.defense.Defender.Frame;
import org.frcsim.physics.ChassisSpec;
import org.frcsim.physics.MujocoWorld.Point;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation2d;

final class DefenderLog {
  private static final String KEY = "Simulation/Defender/";

  private DefenderLog() {}

  private static Translation2d point(Point point) {
    return new Translation2d(point.x(), point.y());
  }

  static void record(Frame frame, ChassisSpec chassis) {
    var order = frame.order();
    var velocity = frame.car().fieldVelocity();
    var drive = frame.drive();
    var supply = drive.supply();
    var seen = order.seen();
    double at = -1;
    Translation2d[] position = {};
    Translation2d[] velocityAt = {};
    if (seen != null) {
      at = seen.time();
      position = new Translation2d[] {point(seen.position())};
      velocityAt = new Translation2d[] {point(seen.velocity())};
    }
    var pose = ChassisLog.pose(frame.car());
    Logger.recordOutput("Simulation/Arena/DefenderPose", new Pose2d[] {pose.toPose2d()});
    Logger.recordOutput("Simulation/Arena/DefenderPose3d", new Pose3d[] {pose});
    Logger.recordOutput(KEY + "GroundedMask", frame.car().groundedMask());
    Logger.recordOutput(KEY + "RunValid", frame.car().spatial().firstFault().isEmpty());
    Logger.recordOutput(
        "Simulation/Arena/DefenderBumper",
        ArenaLayout.outline(
            chassis.bumper().length(),
            chassis.bumper().width(),
            ChassisLog.bumperPose(frame.car())));
    Logger.recordOutput(KEY + "MassKg", chassis.massKg());
    Logger.recordOutput(KEY + "Radius", chassis.wheelRadius());
    Logger.recordOutput(KEY + "Friction", chassis.friction());
    Logger.recordOutput(KEY + "Action", order.action().name());
    Logger.recordOutput(KEY + "DecisionTime", order.time());
    Logger.recordOutput(KEY + "ObservedAt", at);
    Logger.recordOutput(KEY + "Observed", position);
    Logger.recordOutput(KEY + "ObservedVelocity", velocityAt);
    Logger.recordOutput(KEY + "Forecast", point(order.forecast()));
    Logger.recordOutput(KEY + "Target", point(order.target()));
    Logger.recordOutput(KEY + "Request", new Translation2d(drive.requestX(), drive.requestY()));
    Logger.recordOutput(KEY + "Speed", Math.hypot(velocity.vx(), velocity.vy()));
    Logger.recordOutput(KEY + "AccelerationRequest", drive.acceleration());
    Logger.recordOutput(KEY + "TorqueNm", drive.wheelTorqueNm());
    Logger.recordOutput(KEY + "Azimuth", drive.angle());
    Logger.recordOutput(KEY + "Grip", frame.grip());
    Logger.recordOutput(KEY + "Volts", supply.volts());
    Logger.recordOutput(KEY + "Amps", supply.amps());
    Logger.recordOutput(KEY + "AmpHours", supply.ampHours());
    Logger.recordOutput(KEY + "TouchSeconds", frame.touchSeconds());
    Logger.recordOutput(KEY + "PressSeconds", frame.pressSeconds());
  }
}
