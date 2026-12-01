// 按运行模式选择底盘 IO，创建底盘并连接定位与物理世界。
// 实车代号未 commissioning 不创建运动硬件；SIM 摆放独立于定位重置。
package frc.robot.subsystems.drive;

import frc.robot.Constants.Mode;
import java.util.function.DoubleSupplier;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** 底盘装配：模式决定 IO，定位与 generator 由 Drive 内部持有。 */
public final class DriveAssembly {
  public record Built(Drive drive, DriveIO io) {}

  private DriveAssembly() {}

  public static Built create(Mode mode, DriveConfig config, DoubleSupplier clock) {
    DriveIO io = ioFor(mode, config, clock);
    var drive = new Drive(io, config, clock, RobotState::isDisabled);
    return new Built(drive, io);
  }

  private static DriveIO ioFor(Mode mode, DriveConfig config, DoubleSupplier clock) {
    return switch (mode) {
      case SIM -> simIO(config, clock);
      case REPLAY -> new DriveIO() {};
      default -> realIO(mode, config);
    };
  }

  // 实车硬件许可先判定；CombatA/B 各自绑定配置。
  private static DriveIO realIO(Mode mode, DriveConfig config) {
    if (!config.commissioned()) {
      return new DriveIO() {};
    }
    return switch (mode) {
      case COMBAT_A -> new DriveIOCombatA();
      case COMBAT_B -> new DriveIOCombatB();
      default -> new DriveIO() {};
    };
  }

  private static DriveIOSim simIO(DriveConfig config, DoubleSupplier clock) {
    var sim = new DriveIOSim(config, clock, Long.getLong("frc.sim.seed", 6766));
    // 初始物理摆放独立于定位重置和自动开始。
    String placement = System.getProperty("frc.sim.pose", "0,0,0");
    String[] values = placement.split(",");
    if (values.length != 3) {
      throw new IllegalArgumentException("frc.sim.pose requires x,y,yawDegrees");
    }
    sim.world()
        .place(
            new Pose2d(
                Double.parseDouble(values[0]),
                Double.parseDouble(values[1]),
                Rotation2d.fromDegrees(Double.parseDouble(values[2]))),
            0);
    return sim;
  }
}
