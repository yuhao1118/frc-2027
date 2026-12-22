// WPILib 2027 / Phoenix 6 的四轮设备桥。只操作已有 TalonFX、CANcoder 和 Pigeon 的 SimState。
// 每次回调采一组输出，子步保持。车身积分完再写回同一时刻的传感器，绝不叠加规划前馈。
package org.frcsim.wpilib;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.Pigeon2SimState;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import java.util.ArrayList;
import java.util.List;
import org.frcsim.SwerveChassis;
import org.frcsim.SwerveChassis.Input;
import org.frcsim.SwerveChassis.State;
import org.frcsim.SwerveChassis.WheelState;
import org.frcsim.wpilib.power.PhoenixLoads;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;

public final class PhoenixSwerve {
  /** 实际机械安装。与烧进控制器的方向、零位独立，可用于暴露反装。 */
  public record Mount(
      boolean driveClockwise,
      boolean steerClockwise,
      boolean encoderClockwise,
      double encoderOffsetTurns) {
    public static Mount nominal(SwerveModuleConstants<?, ?, ?> module) {
      return new Mount(
          module.DriveMotorInverted,
          module.SteerMotorInverted,
          module.EncoderInverted,
          module.EncoderOffset);
    }
  }

  private final Pigeon2SimState pigeon;
  private final Wheel[] modules = new Wheel[4];
  private final SwerveChassis chassis;
  private PhoenixLoads driveLoads;
  private PhoenixLoads steerLoads;

  public PhoenixSwerve(
      SwerveChassis chassis,
      Pigeon2SimState pigeon,
      SwerveModuleConstants<?, ?, ?>[] config,
      SwerveModule<?, ?, ?>[] devices,
      List<Mount> mounts,
      DCMotor driveMotor,
      DCMotor steerMotor) {
    this.chassis = chassis;
    this.pigeon = pigeon;
    if (devices.length != 4 || config.length != 4 || mounts.size() != 4) {
      throw new IllegalArgumentException("四组设备与物理轮位必须一一对应");
    }
    for (int i = 0; i < 4; i++) {
      modules[i] = new Wheel(config[i], devices[i], mounts.get(i), driveMotor, steerMotor);
    }
    writeSensors(chassis.state(), .005);
  }

  /** 可选的用电采样，与轮位顺序一致。启动设备线程前接入。 */
  public void monitor(PhoenixLoads driveLoads, PhoenixLoads steerLoads) {
    this.driveLoads = driveLoads;
    this.steerLoads = steerLoads;
  }

  /** 设备更新点。Phoenix 自己处理禁用、闭环、制动和电流上限。 */
  public void readOutputs(double volts) {
    check(pigeon.setSupplyVoltage(volts));
    for (int i = 0; i < modules.length; i++) {
      var wheel = modules[i];
      wheel.read(volts);
      if (driveLoads != null) driveLoads.read(i, wheel.drive, volts);
      if (steerLoads != null) steerLoads.read(i, wheel.steer, volts);
    }
  }

  /** 每个物理子步在 Arena.step 前调用。 */
  public void apply(double dt) {
    List<Input> commands = new ArrayList<>(4);
    for (var wheel : modules) commands.add(wheel.advance(dt));
    chassis.drive(commands);
  }

  /** 传感器不随物理子步加速发布。每批最后一次更新后调用，dt 为这批物理步之和。 */
  public void writeSensors(State state, double dt) {
    for (int i = 0; i < 4; i++) modules[i].write(state.wheels().get(i), dt);
    writeGyro(pigeon, state);
  }

  static void writeGyro(Pigeon2SimState pigeon, State state) {
    var attitude = state.spatial();
    double yaw = state.pose().yaw();
    // 陀螺仪安装方向与车身一致。绕世界竖轴转弯时，倾斜的设备会在多根轴上读到角速。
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

  private static ChassisReference reference(boolean clockwise) {
    if (clockwise) return ChassisReference.Clockwise_Positive;
    return ChassisReference.CounterClockwise_Positive;
  }

  private static void check(StatusCode status) {
    if (!status.isOK()) throw new IllegalStateException("Phoenix 仿真回填失败 " + status);
  }

  private static final class Wheel {
    private final TalonFXSimState drive;
    private final TalonFXSimState steer;
    private final CANcoderSimState encoder;
    private final DCMotorSim azimuth;
    private final double steerFriction;
    private final double steerRatio;
    private final double driveRatio;
    private final double newtonMetersPerAmp;
    private double driveTorque;
    private double previousRps;

    Wheel(
        SwerveModuleConstants<?, ?, ?> c,
        SwerveModule<?, ?, ?> device,
        Mount mount,
        DCMotor driveMotor,
        DCMotor steerMotor) {
      if (!(device.getDriveMotor() instanceof TalonFX d)
          || !(device.getSteerMotor() instanceof TalonFX s)
          || !(device.getEncoder() instanceof CANcoder e)
          || c.CouplingGearRatio != 0) {
        throw new IllegalArgumentException("此适配只支持零耦合 TalonFX + CANcoder");
      }
      drive = d.getSimState();
      steer = s.getSimState();
      encoder = e.getSimState();
      drive.Orientation = reference(mount.driveClockwise);
      steer.Orientation = reference(mount.steerClockwise);
      encoder.Orientation = reference(mount.encoderClockwise);
      encoder.SensorOffset = mount.encoderOffsetTurns;
      driveRatio = c.DriveMotorGearRatio;
      steerRatio = c.SteerMotorGearRatio;
      // 26.70.0-alpha-2 的原始 TorqueCurrent 已随控制器 Inverted 变号，
      // Java SimState 还会应用机械 Orientation。先还原电机轴方向，只保留一次机械变换。
      double torqueSign = 1;
      if (c.DriveMotorInverted) torqueSign = -1;
      newtonMetersPerAmp = driveMotor.Kt * driveRatio * torqueSign;
      steerFriction = c.SteerFrictionVoltage;
      azimuth =
          new DCMotorSim(
              Models.singleJointedArmFromPhysicalConstants(steerMotor, c.SteerInertia, steerRatio),
              steerMotor);
    }

    void read(double volts) {
      check(drive.setSupplyVoltage(volts));
      check(steer.setSupplyVoltage(volts));
      check(encoder.setSupplyVoltage(volts));
      driveTorque = drive.getTorqueCurrent() * newtonMetersPerAmp;
      // 同一进程重建设备后，前几帧可能残留上次制动电流。零转速、零电压不能主动起步。
      // 轮轴转动时保留零输出电压下的被动制动力矩。
      if (previousRps == 0 && drive.getMotorVoltage() == 0) driveTorque = 0;
      // 沿用厂商的舵轴静摩擦死区。只给机械模型输入实测输出，不生成电机命令。
      double applied = steer.getMotorVoltage();
      azimuth.setInputVoltage(applied - Math.clamp(applied, -steerFriction, steerFriction));
    }

    Input advance(double dt) {
      double initial = azimuth.getAngularPosition();
      azimuth.update(dt);
      return new Input((initial + azimuth.getAngularPosition()) / 2, driveTorque);
    }

    void write(WheelState state, double dt) {
      double speed = state.radiansPerSecond() * driveRatio / (2 * Math.PI);
      check(drive.setRawRotorPosition(state.radians() * driveRatio / (2 * Math.PI)));
      check(drive.setRotorVelocity(speed));
      check(drive.setRotorAcceleration((speed - previousRps) / dt));
      previousRps = speed;
      double turns = azimuth.getAngularPosition() / (2 * Math.PI);
      double turnsPerSecond = azimuth.getAngularVelocity() / (2 * Math.PI);
      check(steer.setRawRotorPosition(turns * steerRatio));
      check(steer.setRotorVelocity(turnsPerSecond * steerRatio));
      check(
          steer.setRotorAcceleration(
              azimuth.getAngularAcceleration() * steerRatio / (2 * Math.PI)));
      check(encoder.setRawPosition(turns));
      check(encoder.setVelocity(turnsPerSecond));
    }
  }
}
