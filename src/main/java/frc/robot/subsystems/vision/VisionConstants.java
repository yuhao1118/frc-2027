// 定义相机帧质量、时效及观测不确定度的统一策略参数。
// 当前阈值为示例，必须结合相机安装与实际场地验收。
package frc.robot.subsystems.vision;

/** 显式帧质量策略；示例阈值需结合相机与场地验收。 */
public final class VisionConstants {
  private VisionConstants() {}

  public static final double MAX_CAPTURE_AGE_SECONDS = .4;
  public static final double FUTURE_TOLERANCE_SECONDS = .005;
  public static final double MAX_TIME_SYNC_AGE_SECONDS = 5;
  public static final double MAX_TAG_DISTANCE_METERS = 6;
  public static final double MAX_SINGLE_TAG_DISTANCE_METERS = 4;
  public static final double MAX_SINGLE_TAG_AMBIGUITY = .2;
}
