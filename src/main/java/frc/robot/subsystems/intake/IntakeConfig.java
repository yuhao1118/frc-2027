// intake 不可变参数：pivot 与 roller/centering 的 Phoenix 控制参数、行程、容差、超时。
// 位置控制归 Phoenix IO（MotionMagicVoltage Slot0），弧度换算在 IO 边界。
package frc.robot.subsystems.intake;

import frc.robot.subsystems.power.PowerProfile;
import java.util.OptionalDouble;

/** 不可变 intake 参数：设备 ID、Phoenix 控制参数、行程、容差、超时。 */
public record IntakeConfig(
    int pivotMotorId,
    int rollerMotorId,
    int centeringMotorId,
    int linebreakChannel,
    double kPVoltsPerRot, // 160 V/rot（mechanism rot，源码单位）
    double gearing, // 75.7202 rotor rotations per mechanism rotation
    double minRad,
    double maxRad,
    double toleranceRad,
    double settleVelocityRadS,
    double timeoutSeconds,
    // 上层流程查询用的到位稳定时间和送料超时。
    double settleSeconds,
    double feedTimeoutSeconds,
    // 1778 MM 参数（mechanism rot 单位）：cruise 2 rps, accel 200 rps², jerk 2000。
    double pivotMmCruiseRps,
    double pivotMmAccelRps2,
    double pivotMmJerkRps3,
    // 1778 电流限制：pivot stator 70A/supply 50A，roller/centering stator 80A。
    double pivotStatorCurrentLimitAmps,
    double pivotSupplyCurrentLimitAmps,
    double rollerStatorCurrentLimitAmps) {

  public static IntakeConfig subzero() {
    return new IntakeConfig(
        17,
        18,
        19,
        1,
        160.0,
        75.7202,
        0.0,
        Math.toRadians(126.0),
        Math.toRadians(7.0),
        0.1,
        2.0,
        0.15,
        2.0,
        2.0,
        200.0,
        2000.0,
        70.0,
        50.0,
        80.0);
  }

  /** 新轴没有保护档的实测限额，所有档位保留已配置且读回的上限。 */
  OptionalDouble supplyLimit(PowerProfile profile) {
    return switch (profile) {
      case NORMAL, ELEVATOR_UP, CONSERVE, CRITICAL -> OptionalDouble.empty();
    };
  }
}
