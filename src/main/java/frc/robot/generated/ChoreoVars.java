// 导出标定轨迹索引与模型参数，供自动加载及资产校验使用。
// 由 tools/generate_trajectories.py 生成；修改模型后重生成，禁止手改。
package frc.robot.generated;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public final class ChoreoVars {
  private ChoreoVars() {}
  public static final Pose2d CALIBRATION_START =
      new Pose2d(2, 2, Rotation2d.ZERO);
  /** kg; example unmeasured profile. */
  public static final double ROBOT_6766_A_MASSKG = 54.0;
  /** m; example unmeasured profile. */
  public static final double ROBOT_6766_A_WHEELRADIUSMETERS = 0.0508;
  /** m/s; example unmeasured profile. */
  public static final double ROBOT_6766_A_MAXMODULEVELOCITY = 4.7;
  /** kg; example unmeasured profile. */
  public static final double ROBOT_SECONDARY_B_MASSKG = 56.0;
  /** m; example unmeasured profile. */
  public static final double ROBOT_SECONDARY_B_WHEELRADIUSMETERS = 0.0508;
  /** m/s; example unmeasured profile. */
  public static final double ROBOT_SECONDARY_B_MAXMODULEVELOCITY = 4.7;
}
