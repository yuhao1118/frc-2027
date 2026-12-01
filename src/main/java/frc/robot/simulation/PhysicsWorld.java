// 按轮力、质量、惯量与接触模型积分独立机器人的真实位姿。
// 编码器、陀螺及相机从真实位姿生成，绝不读取控制估计器。
package frc.robot.simulation;

import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.MotorModels;
import java.util.Arrays;
import java.util.Optional;
import java.util.Random;
import org.wpilib.math.geometry.*;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.*;
import org.wpilib.math.system.DCMotor;

/** 四轮接触与电机动力学驱动机体积分；真实位姿历史供相机曝光时刻采样。 */
public final class PhysicsWorld {
  private final DriveConfig.DriveModel model;
  private final Translation2d[] contacts;
  private final DCMotor motor;
  private final Random noise;
  private final TimeInterpolatableBuffer<Pose2d> history = TimeInterpolatableBuffer.createBuffer(2);

  // 机体真实状态与执行器目标，均按机体/轮组坐标。
  private Pose2d truth = Pose2d.ZERO;
  private double vx;
  private double vy;
  private double omega;
  private double time;
  private double battery = 12.5;
  private final double[] wheelSpeed = new double[4];
  private final double[] wheelDistance = new double[4];
  private final double[] angle = new double[4];
  private final double[] targetSpeed = new double[4];
  private final double[] targetAngle = new double[4];
  private final double[] ffX = new double[4];
  private final double[] ffY = new double[4];
  private final double[] volts = new double[4];
  private final double[] amps = new double[4];
  private int steps;
  private SensorFaults faults = SensorFaults.nominal();

  // 辨识模式直接给定电压，绕过速度目标链。
  private boolean rawVoltage;
  private boolean rawSteer;
  private double characterizationVolts;

  private record ContactForce(double x, double y, double current) {}

  public PhysicsWorld(DriveConfig config, long seed) {
    model = config.drive();
    contacts = model.moduleTranslations();
    motor = MotorModels.create(model.motor());
    noise = new Random(seed);
    history.addSample(0, truth);
  }

  public void setFaults(SensorFaults faults) {
    this.faults = faults;
  }

  public SensorFaults faults() {
    return faults;
  }

  public void setTargets(SwerveModuleVelocity[] targets, double[] forcesX, double[] forcesY) {
    rawVoltage = false;
    if (targets.length != 4 || forcesX.length != 4 || forcesY.length != 4) {
      throw new IllegalArgumentException("Four module targets and forces required");
    }
    for (int i = 0; i < 4; i++) {
      targetSpeed[i] = targets[i].velocity;
      targetAngle[i] = targets[i].angle.getRadians();
      ffX[i] = forcesX[i];
      ffY[i] = forcesY[i];
    }
  }

  public void stop() {
    rawVoltage = false;
    Arrays.fill(targetSpeed, 0);
    Arrays.fill(ffX, 0);
    Arrays.fill(ffY, 0);
    System.arraycopy(angle, 0, targetAngle, 0, 4);
  }

  public void step(double dt) {
    if (dt <= 0 || dt > .01) {
      throw new IllegalArgumentException("Physics substep must be <=10ms");
    }
    double totalX = 0;
    double totalY = 0;
    double torque = 0;
    double current = 0;
    double traction = model.massKg() * 9.81 * model.friction() * faults.frictionScale() / 4;
    double forcePerAmp = motor.Kt * model.driveRatio() / model.wheelRadiusMeters();
    for (int i = 0; i < 4; i++) {
      var force = stepContact(i, dt, traction, forcePerAmp);
      totalX += force.x();
      totalY += force.y();
      torque += contacts[i].getX() * force.y() - contacts[i].getY() * force.x();
      current += force.current();
    }
    battery = Math.clamp(faults.supplyVolts() - .012 * current, 4, faults.supplyVolts());
    integrateBody(dt, totalX, totalY, torque);
    time += dt;
    steps++;
    history.addSample(time, truth);
  }

  private void updateAngle(int i, double dt) {
    double error = new Rotation2d(targetAngle[i]).minus(new Rotation2d(angle[i])).getRadians();
    double rate = Math.clamp(error / .025, -model.maxSteerRate(), model.maxSteerRate());
    if (rawVoltage && rawSteer) {
      rate = characterizationVolts * 1.5;
    }
    angle[i] += rate * dt;
  }

  private ContactForce stepContact(int i, double dt, double traction, double forcePerAmp) {
    updateAngle(i, dt);
    double cosine = Math.cos(angle[i]);
    double sine = Math.sin(angle[i]);
    double contactX = vx - omega * contacts[i].getY();
    double contactY = vy + omega * contacts[i].getX();
    double longitudinal = contactX * cosine + contactY * sine;
    double lateral = -contactX * sine + contactY * cosine;
    double desiredForce = ffX[i] * cosine + ffY[i] * sine + 450 * (targetSpeed[i] - wheelSpeed[i]);
    desiredForce = Math.clamp(desiredForce, -traction, traction);
    double motorForce = updateMotor(i, desiredForce, forcePerAmp);
    final double stiffness = 1800;
    final double effectiveWheelMass = 2;

    // 隐式积分纵向接触弹性，再按摩擦圆限制轮胎合力。
    double nextSpeed =
        (wheelSpeed[i] + dt * (motorForce + stiffness * longitudinal) / effectiveWheelMass)
            / (1 + dt * stiffness / effectiveWheelMass);
    double tireLong = stiffness * (nextSpeed - longitudinal);
    double tireLat = -240 * lateral;
    double magnitude = Math.hypot(tireLong, tireLat);
    double scale = 1;
    if (magnitude > traction) {
      scale = traction / magnitude;
    }
    tireLong *= scale;
    tireLat *= scale;

    // 打滑时编码器仍累计轮速，不能用车身运动替代轮组实际值。
    wheelSpeed[i] += dt * (motorForce - tireLong) / effectiveWheelMass;
    wheelDistance[i] += wheelSpeed[i] * dt;
    double fx = tireLong * cosine - tireLat * sine;
    double fy = tireLong * sine + tireLat * cosine;
    return new ContactForce(fx, fy, amps[i]);
  }

  private double updateMotor(int i, double desiredForce, double forcePerAmp) {
    double rotorSpeed = wheelSpeed[i] / model.wheelRadiusMeters() * model.driveRatio();
    volts[i] =
        Math.clamp(
            motor.getVoltage(desiredForce / forcePerAmp * motor.Kt, rotorSpeed), -battery, battery);
    if (rawVoltage) {
      volts[i] = Math.clamp(characterizationVolts, -battery, battery);
      if (rawSteer) {
        volts[i] = 0;
      }
    }
    double motorCurrent =
        Math.clamp(
            motor.getCurrent(rotorSpeed, volts[i]),
            -model.slipCurrentAmps(),
            model.slipCurrentAmps());
    amps[i] = Math.abs(motorCurrent);
    return motorCurrent * forcePerAmp;
  }

  private void integrateBody(double dt, double totalX, double totalY, double torque) {
    // 机体坐标导数包含旋转项，场地位移使用 SE(2) 积分。
    double ax = totalX / model.massKg() + omega * vy;
    double ay = totalY / model.massKg() - omega * vx;
    double angularAcceleration = torque / model.inertiaKgMetersSquared();
    truth =
        truth.plus(
            new Twist2d(
                    (vx + .5 * ax * dt) * dt,
                    (vy + .5 * ay * dt) * dt,
                    (omega + .5 * angularAcceleration * dt) * dt)
                .exp());
    vx += ax * dt;
    vy += ay * dt;
    omega += angularAcceleration * dt;
  }

  /** 仅测试用初始条件；定位重置从不移动物理真实位姿。 */
  public void place(Pose2d pose, double timestamp) {
    truth = pose;
    vx = 0;
    vy = 0;
    omega = 0;
    time = timestamp;
    history.clear();
    history.addSample(time, truth);
  }

  public Pose2d pose() {
    return truth;
  }

  public void characterize(double volts, boolean steer) {
    rawVoltage = true;
    rawSteer = steer;
    characterizationVolts = volts;
    if (!steer) {
      Arrays.fill(targetAngle, 0);
    }
  }

  /** 相机在曝光时刻取历史真实位姿；超出范围返回空，由调用方处理。 */
  public Optional<Pose2d> samplePose(double timestamp) {
    var h = history.getInternalBuffer();
    if (h.isEmpty() || timestamp < h.firstKey() || timestamp > h.lastKey()) {
      return Optional.empty();
    }
    return history.getSample(timestamp);
  }

  public ChassisVelocities velocity() {
    return new ChassisVelocities(vx, vy, omega);
  }

  public double time() {
    return time;
  }

  public int steps() {
    return steps;
  }

  public double batteryVolts() {
    return battery;
  }

  public double gyro() {
    return truth.getRotation().getRadians()
        + faults.gyroBiasRadians()
        + noise.nextGaussian() * faults.gyroNoiseRadians();
  }

  public SwerveModulePosition[] sensorPositions() {
    var positions = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      positions[i] =
          new SwerveModulePosition(
              wheelDistance[i] * faults.wheelRadiusScale(), new Rotation2d(angle[i]));
    }
    return positions;
  }

  public SwerveModuleVelocity[] sensorVelocities() {
    var velocities = new SwerveModuleVelocity[4];
    for (int i = 0; i < 4; i++) {
      velocities[i] =
          new SwerveModuleVelocity(
              wheelSpeed[i] * faults.wheelRadiusScale(), new Rotation2d(angle[i]));
    }
    return velocities;
  }

  public double[] driveVolts() {
    return volts.clone();
  }

  public double[] driveAmps() {
    return amps.clone();
  }
}
