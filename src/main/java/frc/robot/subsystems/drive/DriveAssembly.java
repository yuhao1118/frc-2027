// 按运行模式选择底盘 IO；底盘自己持有位姿估计器，并把估计状态发布给 PoseState。
// 实车代号直接创建真实硬件。仅 SIM 可以指定桌面物理模型。
package frc.robot.subsystems.drive;

import frc.robot.Constants.Mode;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PowerState;
import java.util.function.DoubleSupplier;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** 底盘装配：模式决定 IO，位姿估计器随 Drive 创建，估计状态发布到传入的 PoseState。 */
public final class DriveAssembly {
  public record Built(Drive drive, DriveIO io) {}

  public record Setup(Pose2d start, DriveIOSim.Factory factory) {}

  private DriveAssembly() {}

  public static Built create(
      Mode mode,
      DriveConfig config,
      DoubleSupplier clock,
      PoseState poseState,
      PowerState powerState,
      TalonFXLimitWriter limitWriter,
      Setup simulation) {
    DriveIO io = ioFor(mode, config, limitWriter, simulation);
    var drive = new Drive(io, config, RobotState::isDisabled, clock, poseState, powerState);
    return new Built(drive, io);
  }

  // 四种模式各自直选 IO；SIM 有初始摆放解析职责，单独成方法。
  private static DriveIO ioFor(
      Mode mode, DriveConfig config, TalonFXLimitWriter limitWriter, Setup simulation) {
    return switch (mode) {
      case SIM -> {
        if (simulation == null) yield simIO(config, limitWriter);
        yield new DriveIOSim(config, simulation.start(), limitWriter, simulation.factory());
      }
      case REPLAY -> new DriveIO() {};
      case COMBAT_A -> new DriveIOCombatA(limitWriter);
      case COMBAT_B -> new DriveIOCombatB(limitWriter);
    };
  }

  // SIM 复用 CombatA 的 TunerConstants6766 与官方 SimSwerveDrivetrain。
  // 先解析初始摆放再创建 native 设备；之后的 resetPose 会把模型摆到重置的位姿。
  private static DriveIOSim simIO(DriveConfig config, TalonFXLimitWriter limitWriter) {
    return new DriveIOSim(
        config, placement(System.getProperty("frc.sim.pose", "0,0,0")), limitWriter);
  }

  public static Pose2d placement(String placement) {
    String[] values = placement.split(",", -1);
    if (values.length != 3) {
      throw new IllegalArgumentException("frc.sim.pose requires x,y,yawDegrees");
    }
    Pose2d initialPose =
        new Pose2d(
            Double.parseDouble(values[0]),
            Double.parseDouble(values[1]),
            Rotation2d.fromDegrees(Double.parseDouble(values[2])));
    if (!Double.isFinite(initialPose.getX())
        || !Double.isFinite(initialPose.getY())
        || !Double.isFinite(initialPose.getRotation().getRadians()))
      throw new IllegalArgumentException("初始摆位应为有限数值");
    return initialPose;
  }
}
