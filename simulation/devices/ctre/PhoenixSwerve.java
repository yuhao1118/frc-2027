// 从现有 Phoenix 模拟端读取实际转矩，按传动比换到四个行走轴和四个舵轴。
// 两轴都由同一个物理世界积分。每次设备更新只写最后一步的关节读数、姿态和角速度。
package ctre;

import static ctre.PhoenixSignals.check;

import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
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

    // Phoenix 需要相对水平车头的角速度，自行按横滚和俯仰投影到设备轴。
    // MuJoCo 给的是世界向量，这里只消去车头的偏航。
    var rotation = new Rotation3d(0, 0, yaw);
    var omega = attitude.angularVelocity();
    var rates = new Translation3d(omega.x(), omega.y(), omega.z()).rotateBy(rotation.inverse());

    // 蓝墙朝场内的车头为场地 π，Pigeon 原始零位保持不变。
    check(pigeon.setRawYaw(Math.toDegrees(yaw - Math.PI)));
    check(pigeon.setPitch(Math.toDegrees(attitude.pitch())));
    check(pigeon.setRoll(Math.toDegrees(attitude.roll())));
    check(pigeon.setAngularVelocityXProj(Math.toDegrees(rates.getX())));
    check(pigeon.setAngularVelocityYProj(Math.toDegrees(rates.getY())));
    check(pigeon.setAngularVelocityZProj(Math.toDegrees(rates.getZ())));
  }

  private static ChassisReference reference(boolean clockwise) {
    if (clockwise) {
      return ChassisReference.Clockwise_Positive;
    }

    return ChassisReference.CounterClockwise_Positive;
  }

  public static final class Wheel {
    private final Axis drive;
    private final Axis steer;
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
          new Axis(
              drive,
              driveMotor,
              c.DriveMotorGearRatio,
              c.DriveMotorInverted,
              mount.driveClockwise());
      this.steer =
          new Axis(
              steer,
              steerMotor,
              c.SteerMotorGearRatio,
              c.SteerMotorInverted,
              mount.steerClockwise());
      this.encoder = encoder;
      encoder.Orientation = reference(mount.encoderClockwise());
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

  private static final class Axis {
    private final TalonFXSimState motor;
    private final double ratio;
    private final double newtonMetersPerAmp;
    private double previousRps;

    Axis(TalonFXSimState motor, DCMotor model, double ratio, boolean inverted, boolean clockwise) {
      this.motor = motor;
      this.ratio = ratio;
      motor.Orientation = reference(clockwise);

      // 26.70.0-alpha-2 的 TorqueCurrent 包含控制器 Inverted 和机械 Orientation。
      // 先撤销前者，机械安装只算一次。方向矩阵见 MotorDirectionTest。
      double sign = 1;

      if (inverted) {
        sign = -1;
      }

      newtonMetersPerAmp = model.Kt * ratio * sign;
    }

    double torque(double volts) {
      check(motor.setSupplyVoltage(volts));
      double amps = motor.getTorqueCurrent();
      check(motor.getLastStatusCode());

      return amps * newtonMetersPerAmp;
    }

    void write(double radians, double rate, double dt) {
      double speed = rate * ratio / (2 * Math.PI);
      check(motor.setRawRotorPosition(radians * ratio / (2 * Math.PI)));
      check(motor.setRotorVelocity(speed));
      check(motor.setRotorAcceleration((speed - previousRps) / dt));
      previousRps = speed;
    }
  }
}
