// 从现有 Phoenix 模拟端读取实际转矩，按传动比换到四个行走轴和四个舵轴。
// 两轴都由同一个物理世界积分。每次设备更新只写最后一步的关节读数、姿态和角速度。
package ctre;

import static ctre.PhoenixSignals.check;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.Pigeon2SimState;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.ArrayList;
import java.util.List;
import org.frcsim.physics.SwerveChassis.Input;
import org.frcsim.physics.SwerveChassis.State;
import org.frcsim.physics.SwerveChassis.WheelState;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.system.DCMotor;

public final class PhoenixSwerve {
  /** 实际安装方向与零位。可单独反装，与写进控制器的设置相互独立。 */
  public record Mount(
      boolean driveClockwise,
      boolean steerClockwise,
      boolean encoderClockwise,
      double encoderOffsetTurns) {
    public static Mount nominal(SwerveModuleConstants<?, ?, ?> c) {
      return new Mount(
          c.DriveMotorInverted, c.SteerMotorInverted, c.EncoderInverted, c.EncoderOffset);
    }
  }

  private final Pigeon2SimState pigeon;
  private final List<Wheel> wheels;

  public PhoenixSwerve(Pigeon2SimState pigeon, List<Wheel> wheels) {
    if (wheels.size() != 4) {
      throw new IllegalArgumentException("应按 FL、FR、BL、BR 接四组设备");
    }

    this.pigeon = pigeon;
    this.wheels = List.copyOf(wheels);
  }

  /** 子步之间保持这一批实测值。空转和制动时也用同一条信号链。 */
  public List<Input> readOutputs(double volts) {
    check(pigeon.setSupplyVoltage(volts));
    var commands = new ArrayList<Input>(4);

    for (var wheel : wheels) {
      commands.add(wheel.read(volts));
    }

    return List.copyOf(commands);
  }

  public void writeSensors(State state, double dt) {
    for (int i = 0; i < 4; i++) {
      wheels.get(i).write(state.wheels().get(i), dt);
    }

    writeGyro(pigeon, state);
  }

  static void writeGyro(Pigeon2SimState pigeon, State state) {
    var attitude = state.spatial();
    double yaw = state.pose().yaw();

    // Pigeon 读取机身轴角速。倾斜的车绕世界竖轴转弯时，多根轴会同时有读数。
    var rotation = new Rotation3d(attitude.roll(), attitude.pitch(), yaw);
    var omega = attitude.angularVelocity();
    var rates = new Translation3d(omega.x(), omega.y(), omega.z()).rotateBy(rotation.inverse());

    check(pigeon.setRawYaw(Math.toDegrees(yaw)));
    check(pigeon.setPitch(Math.toDegrees(attitude.pitch())));
    check(pigeon.setRoll(Math.toDegrees(attitude.roll())));
    check(pigeon.setAngularVelocityX(Math.toDegrees(rates.getX())));
    check(pigeon.setAngularVelocityY(Math.toDegrees(rates.getY())));
    check(pigeon.setAngularVelocityZ(Math.toDegrees(rates.getZ())));
  }

  public static final class Wheel {
    private final PhoenixJointMotor drive;
    private final PhoenixJointMotor steer;
    private final CANcoderSimState encoder;

    public Wheel(
        TalonFXSimState drive,
        TalonFXSimState steer,
        CANcoderSimState encoder,
        SwerveModuleConstants<?, ?, ?> c,
        Mount mount,
        DCMotor driveMotor,
        DCMotor steerMotor) {
      this.drive =
          new PhoenixJointMotor(
              drive,
              driveMotor,
              c.DriveMotorGearRatio,
              c.DriveMotorInverted,
              mount.driveClockwise());
      this.steer =
          new PhoenixJointMotor(
              steer,
              steerMotor,
              c.SteerMotorGearRatio,
              c.SteerMotorInverted,
              mount.steerClockwise());
      this.encoder = encoder;
      encoder.Orientation = PhoenixJointMotor.reference(mount.encoderClockwise());
      encoder.SensorOffset = mount.encoderOffsetTurns();
    }

    private Input read(double volts) {
      check(encoder.setSupplyVoltage(volts));
      return new Input(drive.torque(volts), steer.torque(volts));
    }

    private void write(WheelState state, double dt) {
      drive.write(state.radians(), state.radiansPerSecond(), dt);
      steer.write(state.azimuth(), state.steerRate(), dt);
      check(encoder.setRawPosition(state.azimuth() / (2 * Math.PI)));
      check(encoder.setVelocity(state.steerRate() / (2 * Math.PI)));
    }
  }
}
