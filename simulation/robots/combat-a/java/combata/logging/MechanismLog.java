// 从同一批不可变快照记录四个关节和滚轮相位，主线程不碰仍在推进的轴。
// 同车接触按实际发生的子步记录，外部碰撞仍由 WorldLog 统计。
package combata.logging;

import combata.world.PhysicsLoop;
import frc.robot.robotstate.RobotComponentState;
import java.util.ArrayList;
import org.frcsim.physics.SwerveChassis;
import org.littletonrobotics.junction.Logger;
import subzero.ArmModel;
import subzero.ElevatorModel;
import subzero.IntakeModel;

public final class MechanismLog {
  private static final String KEY = "Simulation/Mechanisms/";
  private final int stage, carriage, arm, intake;

  public MechanismLog(SwerveChassis car) {
    stage = car.axis(ElevatorModel.STAGE).index();
    carriage = car.axis(ElevatorModel.CARRIAGE).index();
    arm = car.axis(ArmModel.PIVOT).index();
    intake = car.axis(IntakeModel.PIVOT).index();
  }

  public void record(PhysicsLoop.Snapshot snapshot) {
    var batch = snapshot.current();
    var joints = batch.last().car().joints();
    var first = joints.get(stage);
    var second = joints.get(carriage);
    var pivot = joints.get(arm);
    var pickup = joints.get(intake);
    var rolls = batch.rollers();
    double height = first.position() + second.position();
    Logger.recordOutput(KEY + "StageMeters", first.position());
    Logger.recordOutput(KEY + "CarriageMeters", height);
    Logger.recordOutput(KEY + "ArmRad", pivot.position());
    Logger.recordOutput(KEY + "IntakeRad", pickup.position());
    Logger.recordOutput(KEY + "LiftForceNewtons", first.effort());
    Logger.recordOutput(KEY + "ArmTorqueNm", pivot.effort());
    Logger.recordOutput(KEY + "IntakeTorqueNm", pickup.effort());
    Logger.recordOutput(
        KEY + "RollerRad", new double[] {rolls.arm(), rolls.intake(), rolls.centering()});
    Logger.recordOutput(
        KEY + "Components",
        RobotComponentState.computeComponents(
            first.position(),
            height,
            pivot.position(),
            rolls.arm(),
            pickup.position(),
            rolls.intake(),
            rolls.centering()));
    var pairs = new ArrayList<String>();
    var times = new ArrayList<Double>();
    var impulses = new ArrayList<Double>();
    for (var step : snapshot.steps()) {
      for (var hit : step.car().partContacts()) {
        pairs.add(hit.first() + "/" + hit.second());
        times.add(step.time());
        impulses.add(hit.impulse());
      }
    }
    Logger.recordOutput(KEY + "ContactPairs", pairs.toArray(String[]::new));
    Logger.recordOutput(
        KEY + "ContactSeconds", times.stream().mapToDouble(Double::doubleValue).toArray());
    Logger.recordOutput(
        KEY + "ContactImpulses", impulses.stream().mapToDouble(Double::doubleValue).toArray());
  }
}
