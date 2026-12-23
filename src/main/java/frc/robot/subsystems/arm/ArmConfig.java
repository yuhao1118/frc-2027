// 手臂不可变参数：pivot 与 roller 的 Phoenix 控制参数、行程、容差、超时。
// 位置控制归 Phoenix IO（MotionMagicVoltage Slot0 + native Arm_Cosine 重力），弧度换算在 IO 边界。
package frc.robot.subsystems.arm;

import frc.robot.subsystems.power.PowerProfile;
import java.util.OptionalDouble;

/** 不可变手臂参数：设备 ID、Phoenix 控制参数、行程、容差、超时与 roller duty/电流阈值。 */
public record ArmConfig(
    int pivotMotorId,
    int rollerMotorId,
    int cancoderId,
    double kPVoltsPerRot, // 80 V/rot（mechanism rot，源码单位）
    double kVVoltsPerRotPerSec, // 0.1 V/(rot/s)
    double kGVolts, // 0.33 V，native Arm_Cosine 重力前馈
    double gravityArmPositionOffsetRot, // -0.25 rot，使 cos 等价 sin(θ_from_down)
    double gearing, // 67.5 rotor rotations per mechanism rotation
    double toleranceRad,
    double timeoutSeconds,
    double coralDebounceSeconds,
    double algaeDebounceSeconds,
    double idleCurrentThresholdAmps,
    double activeCurrentThresholdAmps,
    // 上层流程查询用的阈值：到位的稳定速度与时间；送料超时；吐料时判定物料离开的电流与时间，以及卡料电流。
    double stableVelocityRadS,
    double settleSeconds,
    double feedTimeoutSeconds,
    double clearingSeconds,
    double clearingCurrentThresholdAmps,
    double jamCurrentThresholdAmps,
    // CANcoder 启动校准：encoderRaw = armMechRot / encoderRatio + encoderOffset。
    double encoderRatio, // 2.2222 arm rot / encoder rot
    double encoderOffsetRot, // 0.7209 encoder rotations
    // 1778 MM 参数（mechanism rot 单位）：cruise 2 rps, accel 4.5 rps², jerk 9999。
    double pivotMmCruiseRps,
    double pivotMmAccelRps2,
    double pivotMmJerkRps3,
    // 1778 电流限制：pivot stator 70A/supply 50A，roller stator 80A。
    double pivotStatorCurrentLimitAmps,
    double pivotSupplyCurrentLimitAmps,
    double rollerStatorCurrentLimitAmps) {

  public static final double MIN_RAD = Math.toRadians(-350.0);
  public static final double MAX_RAD = Math.toRadians(350.0);

  public static ArmConfig subzero() {
    return new ArmConfig(
        15, 16, 20, 80.0, 0.1, 0.33, -0.25, 67.5, 0.1, 3.0, 0.15, 0.25, 10.0, 20.0, 0.1, 0.15, 2.0,
        0.15, 5.0, 25.0, 2.2222, 0.7209, 2.0, 4.5, 9999.0, 70.0, 50.0, 80.0);
  }

  /** 新轴没有保护档的实测限额，所有档位保留已配置且读回的上限。 */
  OptionalDouble supplyLimit(PowerProfile profile) {
    return switch (profile) {
      case NORMAL, ELEVATOR_UP, CONSERVE, CRITICAL -> OptionalDouble.empty();
    };
  }
}
