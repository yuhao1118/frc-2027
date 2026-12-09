// 纯策略：根据蓝方坐标位姿+reef 中心计算 reef 近侧与净空，并按 1778 算法选 arm 等价角分支和近距离钳制。
// 不读子系统、不读场地布局对象，只用传入的 pose 和 reef 中心。reef 中心由 FieldGeometry 供应。
package frc.robot.subsystems.superstructure;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.MathUtil;

/**
 * Reef 感知纯策略：reef 近侧 + 净空 + 等价角分支 + 近距离钳制。
 *
 * <p>所有方法纯函数，不访问 CAN/NT/子系统，适用于回放重算。
 */
public final class ReefStrategy {
  // 70in / 60in，源 1778 Constants.kt L264–265。
  static final double SAFE_DISTANCE_FROM_REEF_CENTER = 1.778;
  static final double SAFE_PLACEMENT_DISTANCE = 1.524;
  static final double DEADZONE_RAD = Math.toRadians(20.0);
  static final double SAFE_INSIDE_ROBOT_ANGLE = Math.toRadians(40.0);
  static final double PHYSICAL_MIN_RAD = Math.toRadians(-350.0);
  static final double PHYSICAL_MAX_RAD = Math.toRadians(350.0);

  /** reef 近侧。 */
  public enum ReefSide {
    RIGHT,
    LEFT,
    NEITHER
  }

  /** 本周期 reef 感知快照：近侧 + 净空 + 有效性。 */
  public record ReefContext(
      ReefSide sideCloserToReef,
      boolean atSafeReefDistance,
      boolean atSafePlacementDistance,
      boolean localizationValid,
      boolean allianceKnown) {

    /** 定位不可信或联盟未知时：不猜侧、不放行净空。 */
    public static ReefContext invalid() {
      return new ReefContext(ReefSide.NEITHER, false, false, false, false);
    }
  }

  /**
   * 蓝方坐标 pose + reef 中心 + 定位质量 → ReefContext。
   *
   * <p>precise 作为 reef 感知门槛：位姿不够精确时不猜侧也不放行净空（安全保守）。reef 中心已按联盟镜像（红方 X 由 FieldGeometry.reefCenter
   * 处理）。
   */
  public static ReefContext compute(
      Pose2d pose, Translation2d reefCenter, boolean allianceKnown, boolean precise) {
    // 保留两个真实有效性标志：定位可信需要 pose 且 precise；联盟独立判断。
    // 这样日志能区分定位不足与联盟未知，不会因 !precise 把联盟也写成 false。
    boolean localizationValid = pose != null && precise;
    if (!localizationValid || !allianceKnown) {
      return new ReefContext(ReefSide.NEITHER, false, false, localizationValid, allianceKnown);
    }
    double dx = reefCenter.getX() - pose.getX();
    double dy = reefCenter.getY() - pose.getY();
    // reef 中心方向与 robot-right 方向的夹角。
    double dirToReef = Math.atan2(dy, dx);
    double robotRight = pose.getRotation().getRadians() - Math.PI / 2;
    double ang = angleBetween(dirToReef, robotRight);

    ReefSide side;
    if (Math.PI / 2 - DEADZONE_RAD < ang && ang < Math.PI / 2 + DEADZONE_RAD) {
      side = ReefSide.NEITHER;
    } else if (ang < Math.PI / 2) {
      side = ReefSide.RIGHT;
    } else {
      side = ReefSide.LEFT;
    }

    double dist = Math.hypot(dx, dy);
    return new ReefContext(
        side, dist > SAFE_DISTANCE_FROM_REEF_CENTER, dist > SAFE_PLACEMENT_DISTANCE, true, true);
  }

  /**
   * 1778 reef 感知等价角选择：两候选（正/负分支），reef 右且 arm&lt;90° 选负分支（向左绕）， reef 左且 arm&gt;-90° 选正分支。NEITHER
   * 选最近。分支在动作开始锁定，动作中不重选。
   *
   * <p>wrap 后正分支 [0,2π) 与负分支 [-2π,0) 至少有一个在 ±350° 行程内，无需兜底。
   */
  public static double resolveReefAwareArmTarget(
      double raw, double armMeasuredRad, ReefSide reefSide) {
    double pos = wrapTo0To2PI(raw);
    double neg = pos - 2.0 * Math.PI;
    boolean posLegal = pos <= PHYSICAL_MAX_RAD + 1e-9;
    boolean negLegal = neg >= PHYSICAL_MIN_RAD - 1e-9;

    double selected;
    if (reefSide == ReefSide.RIGHT) {
      if (armMeasuredRad < Math.PI / 2) {
        // 向左绕（负分支）；负分支不可用时用正分支。
        if (negLegal) {
          selected = neg;
        } else {
          selected = pos;
        }
      } else {
        if (posLegal) {
          selected = pos;
        } else {
          selected = neg;
        }
      }
    } else if (reefSide == ReefSide.LEFT) {
      if (armMeasuredRad > -Math.PI / 2) {
        // 向右绕（正分支）；正分支不可用时用负分支。
        if (posLegal) {
          selected = pos;
        } else {
          selected = neg;
        }
      } else {
        if (negLegal) {
          selected = neg;
        } else {
          selected = pos;
        }
      }
    } else {
      // NEITHER：选离实测最近的合法候选。
      double posDist = Math.abs(pos - armMeasuredRad);
      double negDist = Math.abs(neg - armMeasuredRad);
      if (posLegal && (!negLegal || posDist <= negDist)) {
        selected = pos;
      } else {
        selected = neg;
      }
    }
    return Math.clamp(selected, PHYSICAL_MIN_RAD, PHYSICAL_MAX_RAD);
  }

  /**
   * Reef 近距离 arm 钳制（1778 Arm.kt L202–218）。
   *
   * <p>reefClampActive=false 时不钳制（L1/Algae/普通取料不受影响）。 reefClampActive=true 且定位不可信时保持当前 arm
   * 角（hold），不放行。 reefClampActive=true 且定位可信时按 1778 规则钳制。
   */
  public static double clampReefProximity(
      double armTarget, double armMeasuredRad, ReefContext reef, boolean reefClampActive) {
    if (!reefClampActive) {
      return armTarget;
    }
    if (!reef.localizationValid() || !reef.allianceKnown()) {
      // 不可信时保持当前 arm 角，等待定位恢复。
      return armMeasuredRad;
    }
    if (reef.atSafeReefDistance()) {
      return armTarget;
    }
    if (armMeasuredRad > Math.PI / 2
        && armTarget < Math.PI / 2
        && reef.sideCloserToReef() == ReefSide.RIGHT) {
      return Math.max(armTarget, Math.PI - SAFE_INSIDE_ROBOT_ANGLE);
    }
    if (armMeasuredRad < -Math.PI / 2
        && armTarget > -Math.PI / 2
        && reef.sideCloserToReef() == ReefSide.LEFT) {
      return Math.min(armTarget, -Math.PI + SAFE_INSIDE_ROBOT_ANGLE);
    }
    return armTarget;
  }

  // 两方向夹角（0..π），用点积公式。
  private static double angleBetween(double a1, double a2) {
    double cos = Math.cos(a1) * Math.cos(a2) + Math.sin(a1) * Math.sin(a2);
    return Math.acos(Math.clamp(cos, -1.0, 1.0));
  }

  // 包装到 [0, 2π)。
  private static double wrapTo0To2PI(double rad) {
    double mod = MathUtil.angleModulus(rad);
    if (mod < 0) {
      return mod + 2.0 * Math.PI;
    }
    return mod;
  }

  private ReefStrategy() {}
}
