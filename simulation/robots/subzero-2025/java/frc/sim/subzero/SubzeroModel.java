// 把分级电梯、手臂和 intake 装到训练底盘上。尺寸以机器人地面原点为基准。
// 初始姿态只在建模时设置，设备偏置与控制目标均不能改变物理真值。
package frc.sim.subzero;

import java.util.List;
import org.frcsim.physics.ChassisSpec;

public final class SubzeroModel {
  private SubzeroModel() {}

  public static ChassisSpec assemble(ChassisSpec drive) {
    return assemble(drive, .60, Math.PI, 0);
  }

  public static ChassisSpec assemble(ChassisSpec drive, double height, double arm, double intake) {
    var lift = ElevatorModel.lift(height, ElevatorModel.carriage(), List.of(ArmModel.arm(arm)));
    return ChassisModel.assemble(drive, List.of(lift, IntakeModel.intake(intake)));
  }
}
