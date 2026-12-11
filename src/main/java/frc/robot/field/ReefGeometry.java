// reef 的几何判断：机器人相对 reef 中心在哪一侧、离得够不够远、手臂能不能朝 reef 转。
// 纯函数：只用传入的位姿、reef 中心和定位是否有效，不读设备。reef 中心由 FieldTransforms 按联盟换边后提供。
package frc.robot.field;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.MathUtil;

/** reef 的几何判断：reef 近侧、距离门、手臂的转动方向和近距离限制。 */
public final class ReefGeometry {
  // 70in / 60in，源 1778 Constants.kt L264–265。
  private static final double SAFE_DISTANCE_FROM_REEF_CENTER = 1.778;
  private static final double SAFE_PLACEMENT_DISTANCE = 1.524;
  private static final double DEADZONE_RAD = Math.toRadians(20.0);
  private static final double SAFE_INSIDE_ROBOT_ANGLE = Math.toRadians(40.0);
  private static final double PHYSICAL_MIN_RAD = Math.toRadians(-350.0);
  private static final double PHYSICAL_MAX_RAD = Math.toRadians(350.0);

  /** reef 近侧：reef 中心在机器人的右侧还是左侧。 */
  public enum ReefSide {
    RIGHT,
    LEFT,
    NEITHER
  }

  /** 一次 reef 感知的结果：近侧、两道距离门，以及定位和联盟是否有效。 */
  public record ReefContext(
      ReefSide sideCloserToReef,
      boolean atSafeReefDistance,
      boolean atSafePlacementDistance,
      boolean localizationValid,
      boolean allianceKnown) {

    /** 定位不可信或联盟未知时的结果：不猜侧，不放行净空。 */
    public static ReefContext invalid() {
      return new ReefContext(ReefSide.NEITHER, false, false, false, false);
    }
  }

  /**
   * 按蓝方坐标的位姿、reef 中心、定位是否有效，算出 reef 感知结果。
   *
   * <p>位姿不够精确时不猜侧，也不放行净空。两个有效性标志分别保留：日志能区分定位不足和联盟未知。
   */
  public static ReefContext compute(
      Pose2d pose, Translation2d reefCenter, boolean allianceKnown, boolean precise) {
    boolean localizationValid = pose != null && precise;
    if (!localizationValid || !allianceKnown) {
      return new ReefContext(ReefSide.NEITHER, false, false, localizationValid, allianceKnown);
    }
    double dx = reefCenter.getX() - pose.getX();
    double dy = reefCenter.getY() - pose.getY();
    // reef 中心方向与 robot-right 方向的夹角。
    double dirToReef = Math.atan2(dy, dx);
    double robotRight = pose.getRotation().getRadians() - Math.PI / 2;
    double angleToReefCenter = angleBetween(dirToReef, robotRight);

    ReefSide side;
    if (Math.PI / 2 - DEADZONE_RAD < angleToReefCenter
        && angleToReefCenter < Math.PI / 2 + DEADZONE_RAD) {
      side = ReefSide.NEITHER;
    } else if (angleToReefCenter < Math.PI / 2) {
      side = ReefSide.RIGHT;
    } else {
      side = ReefSide.LEFT;
    }

    double distanceToReefCenter = Math.hypot(dx, dy);
    return new ReefContext(
        side,
        distanceToReefCenter > SAFE_DISTANCE_FROM_REEF_CENTER,
        distanceToReefCenter > SAFE_PLACEMENT_DISTANCE,
        true,
        true);
  }

  /**
   * 手臂转到指定角度时走哪一支。同一个角度有正负两支可选：reef 在右侧且手臂在上半圈时向左绕，reef 在左侧且手臂在 下半圈时向右绕，其余情况选离实测最近的合法角。
   *
   * <p>包装到 [0, 2π) 的正分支和 (-2π, 0) 的负分支里，至少有一支在 ±350° 的行程内。
   */
  public static double resolveReefAwareArmTarget(
      double raw, double armMeasuredRad, ReefSide reefSide) {
    double positiveBranch = wrapToZeroToTwoPi(raw);
    double negativeBranch = positiveBranch - 2.0 * Math.PI;
    boolean positiveLegal = positiveBranch <= PHYSICAL_MAX_RAD + 1e-9;
    boolean negativeLegal = negativeBranch >= PHYSICAL_MIN_RAD - 1e-9;

    double selected;
    if (reefSide == ReefSide.RIGHT) {
      if (armMeasuredRad < Math.PI / 2) {
        // 向左绕（负分支）；负分支不可用时用正分支。
        if (negativeLegal) {
          selected = negativeBranch;
        } else {
          selected = positiveBranch;
        }
      } else {
        if (positiveLegal) {
          selected = positiveBranch;
        } else {
          selected = negativeBranch;
        }
      }
    } else if (reefSide == ReefSide.LEFT) {
      if (armMeasuredRad > -Math.PI / 2) {
        // 向右绕（正分支）；正分支不可用时用负分支。
        if (positiveLegal) {
          selected = positiveBranch;
        } else {
          selected = negativeBranch;
        }
      } else {
        if (negativeLegal) {
          selected = negativeBranch;
        } else {
          selected = positiveBranch;
        }
      }
    } else {
      // 判不出侧：选离实测最近的合法候选。
      double positiveDistance = Math.abs(positiveBranch - armMeasuredRad);
      double negativeDistance = Math.abs(negativeBranch - armMeasuredRad);
      if (positiveLegal && (!negativeLegal || positiveDistance <= negativeDistance)) {
        selected = positiveBranch;
      } else {
        selected = negativeBranch;
      }
    }
    return Math.clamp(selected, PHYSICAL_MIN_RAD, PHYSICAL_MAX_RAD);
  }

  /**
   * 离 reef 太近时限制手臂的目标，不让它转向 reef。
   *
   * <p>reefClampActive 为 false 时不限制。限制生效但定位不可信时，手臂保持当前角度。定位可信且已离开 reef 的安全距离时， 不限制。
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
    // 手臂在上半圈且 reef 在右：目标不能越过车内的安全角度。
    boolean crossingFromAbove =
        armMeasuredRad > Math.PI / 2
            && armTarget < Math.PI / 2
            && reef.sideCloserToReef() == ReefSide.RIGHT;
    if (crossingFromAbove) {
      return Math.max(armTarget, Math.PI - SAFE_INSIDE_ROBOT_ANGLE);
    }
    // 手臂在下半圈且 reef 在左：目标不能越过车内的安全角度。
    boolean crossingFromBelow =
        armMeasuredRad < -Math.PI / 2
            && armTarget > -Math.PI / 2
            && reef.sideCloserToReef() == ReefSide.LEFT;
    if (crossingFromBelow) {
      return Math.min(armTarget, -Math.PI + SAFE_INSIDE_ROBOT_ANGLE);
    }
    return armTarget;
  }

  // 两方向夹角（0..π），用点积公式。
  private static double angleBetween(double first, double second) {
    double cosine = Math.cos(first) * Math.cos(second) + Math.sin(first) * Math.sin(second);
    return Math.acos(Math.clamp(cosine, -1.0, 1.0));
  }

  // 包装到 [0, 2π)。
  private static double wrapToZeroToTwoPi(double rad) {
    double wrapped = MathUtil.angleModulus(rad);
    if (wrapped < 0) {
      return wrapped + 2.0 * Math.PI;
    }
    return wrapped;
  }

  private ReefGeometry() {}
}
