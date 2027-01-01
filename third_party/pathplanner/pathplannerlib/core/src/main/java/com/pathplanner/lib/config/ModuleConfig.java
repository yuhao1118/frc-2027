package com.pathplanner.lib.config;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Meters;

import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;

/** Configuration class describing a robot's drive module */
public class ModuleConfig {

  /** Wheel radius in meters */
  public final double wheelRadiusMeters;

  /** Maximum wheel speed under load, in meters per second. */
  public final double maxDriveVelocityMPS;

  /** The coefficient of friction between the drive wheel and the carpet. */
  public final double wheelCOF;

  /** The DCMotor representing the drive gearbox, including gear reduction */
  public final DCMotor driveMotor;

  /** The current limit of the drive motor, in Amps */
  public final double driveCurrentLimit;

  /** Maximum wheel angular speed under load, in radians per second. */
  public final double maxDriveVelocityRadPerSec;

  /** Torque lost to drivetrain friction, in newton-meters. */
  public final double torqueLoss;

  /** Configures a geared module using WPILib distance and current measures. */
  public ModuleConfig(
      Distance wheelRadius,
      double wheelCOF,
      DCMotor driveMotor,
      Current driveCurrentLimit,
      Current frictionTorqueCurrent) {
    this(
        wheelRadius.in(Meters),
        wheelCOF,
        driveMotor,
        driveCurrentLimit.in(Amps),
        frictionTorqueCurrent.in(Amps));
  }

  /**
   * Configures a geared module. Supply the wheel radius in meters and the drive limit and friction
   * currents in amps.
   */
  public ModuleConfig(
      double wheelRadiusMeters,
      double wheelCOF,
      DCMotor driveMotor,
      double driveCurrentLimit,
      double frictionTorqueCurrent) {
    if (!(wheelRadiusMeters > 0
            && wheelCOF > 0
            && driveCurrentLimit > 0
            && frictionTorqueCurrent >= 0)
        || !Double.isFinite(
            wheelRadiusMeters + wheelCOF + driveCurrentLimit + frictionTorqueCurrent)) {
      throw new IllegalArgumentException("Invalid swerve module configuration");
    }
    this.wheelRadiusMeters = wheelRadiusMeters;
    this.wheelCOF = wheelCOF;
    this.driveMotor = driveMotor;
    this.driveCurrentLimit = driveCurrentLimit;
    torqueLoss = driveMotor.getTorque(frictionTorqueCurrent);
    maxDriveVelocityRadPerSec = Math.max(0, driveMotor.getVelocity(torqueLoss, 12.0));
    maxDriveVelocityMPS = maxDriveVelocityRadPerSec * wheelRadiusMeters;
  }
}
