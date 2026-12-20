// 6766 实车底盘 IO，按队号绑定对应的生成常量。
// 每次装配使用独立的轮组配置，避免 Phoenix 写回生成常量。
package frc.robot.subsystems.drive;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.robot.generated.TunerConstants6766;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;

public final class DriveIOCombatA extends DriveIOPhoenix {
  public DriveIOCombatA(TalonFXLimitWriter limitWriter) {
    super(limitWriter, DriveConfig.combatA(), TunerConstants6766.DrivetrainConstants, modules());
  }

  static SwerveModuleConstants<?, ?, ?>[] modules() {
    return new SwerveModuleConstants<?, ?, ?>[] {
      moduleCopy(TunerConstants6766.FrontLeft),
      moduleCopy(TunerConstants6766.FrontRight),
      moduleCopy(TunerConstants6766.BackLeft),
      moduleCopy(TunerConstants6766.BackRight)
    };
  }
}
