// 12429 实车底盘 IO，按队号绑定对应的生成常量。
// 每次装配使用独立的轮组配置，避免 Phoenix 写回生成常量。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.robot.generated.TunerConstants12429;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;

public final class DriveIOCombatB extends DriveIOPhoenix {
  public DriveIOCombatB(TalonFXLimitWriter limitWriter) {
    super(limitWriter, DriveConfig.combatB(), TunerConstants12429.DrivetrainConstants, modules());
  }

  static SwerveModuleConstants<?, ?, ?>[] modules() {
    return new SwerveModuleConstants<?, ?, ?>[] {
      moduleCopy(TunerConstants12429.FrontLeft),
      moduleCopy(TunerConstants12429.FrontRight),
      moduleCopy(TunerConstants12429.BackLeft),
      moduleCopy(TunerConstants12429.BackRight)
    };
  }
}
