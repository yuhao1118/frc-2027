// 底盘机构交给定位器的原始轮组批次，不绑定具体设备。
// 各数组按采样排列，距离与角度在每个采样后接四轮（FL、FR、BL、BR）。
package frc.robot.subsystems.drive;

import org.wpilib.math.kinematics.ChassisVelocities;

/** 一个控制周期的轮组批次与设备状态，时间戳用 WPILib 秒。 */
public record DrivetrainObservation(
    boolean connected,
    boolean odometryValid,
    boolean deviceReset,
    double[] sampleTimestamps,
    double[] sampleYawRadians,
    double[] sampleDistancesMeters,
    double[] sampleAnglesRadians,
    boolean[] sampleValid,
    ChassisVelocities velocity) {}
