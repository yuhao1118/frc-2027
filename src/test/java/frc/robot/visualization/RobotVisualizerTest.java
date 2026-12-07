// 验证 RobotVisualizer 算出的 8 项纯 robot-relative 组件位姿随电梯高度与机构角度变化。
// 不启动 HAL/Logger，只测纯函数 computeComponents；不消费 FusedPose/modulePositions。
// 滚轮偏移使用 RobotVisualizer 内部常量的实际值（GLB 实测），验证真实父子变换。
package frc.robot.visualization;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;

/** 8 组件数组坐标与 spec Visualizer 表的 robot-relative 级联规则一致。 */
class RobotVisualizerTest {
  // 与 RobotVisualizer 内部常量同步的真实滚轮偏移（GLB 实测轴中心）。
  private static final double ARM_ROLLER_X = 0.14;
  private static final double ARM_ROLLER_Z = 0.5334;
  private static final double INTAKE_ROLLER_X = -0.163213577526087;
  private static final double INTAKE_ROLLER_Z = 0.25552038606502103;
  private static final double INTAKE_CENTERING_X = -0.014559346073914015;
  private static final double INTAKE_CENTERING_Z = 0.23578457422380306;
  private static final double ARM_MOUNT_X = 0.0889;
  private static final double ARM_MOUNT_Z = 0.22225;
  private static final double INTAKE_MOUNT_X = 0.3302;
  private static final double INTAKE_MOUNT_Z = 0.17145;

  @Test
  void eightComponentsAtZeroHeightMatchFixedMounts() {
    Pose3d[] c = RobotVisualizer.computeComponents(0.0, Math.PI, 0.0, 0.0, 0.0, 0.0);
    assertEquals(8, c.length);
    // model_0 BaseStage 在原点（电梯 datum X=0/Y=0，移除旧 ELEVATOR_MOUNT）。
    assertEquals(0, c[0].getX(), 1e-9);
    assertEquals(0, c[0].getY(), 1e-9);
    assertEquals(0, c[0].getZ(), 1e-9);
    // h=0 时一级在 0、二级在 0。
    assertEquals(0, c[1].getZ(), 1e-9);
    assertEquals(0, c[2].getZ(), 1e-9);
    // arm mount (0.0889, 0, 0.22225+h)。
    assertEquals(ARM_MOUNT_X, c[3].getX(), 1e-9);
    assertEquals(ARM_MOUNT_Z, c[3].getZ(), 1e-9);
    // intake mount (0.3302, 0, 0.17145)。
    assertEquals(INTAKE_MOUNT_X, c[4].getX(), 1e-9);
    assertEquals(INTAKE_MOUNT_Z, c[4].getZ(), 1e-9);
  }

  @Test
  void stagesRiseWithHeight() {
    double h = 0.5;
    Pose3d[] c = RobotVisualizer.computeComponents(h, Math.PI, 0.0, 0.0, 0.0, 0.0);
    // 一级 h/2、二级 h、arm 随 h 上升；intake 绝对不随 h。
    assertEquals(h / 2, c[1].getZ(), 1e-9);
    assertEquals(h, c[2].getZ(), 1e-9);
    assertEquals(ARM_MOUNT_Z + h, c[3].getZ(), 1e-9);
    assertEquals(INTAKE_MOUNT_Z, c[4].getZ(), 1e-9);
  }

  @Test
  void armRollerFollowsArmPivotRotation() {
    // armRad=0（arm 下垂）：armRot roll=π。roller 偏移 (ARM_ROLLER_X,0,ARM_ROLLER_Z) 绕 X 转 π →
    // (ARM_ROLLER_X,0,-ARM_ROLLER_Z)。roller 在 arm 下方。
    Pose3d[] c = RobotVisualizer.computeComponents(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    assertEquals(ARM_MOUNT_X + ARM_ROLLER_X, c[5].getX(), 1e-6);
    assertEquals(ARM_MOUNT_Z - ARM_ROLLER_Z, c[5].getZ(), 1e-6);
    // armRad=π（arm 竖直向上）：armRot roll=0。roller 偏移不旋转，在 arm 上方。
    Pose3d[] c2 = RobotVisualizer.computeComponents(0.0, Math.PI, 0.0, 0.0, 0.0, 0.0);
    assertEquals(ARM_MOUNT_X + ARM_ROLLER_X, c2[5].getX(), 1e-6);
    assertEquals(ARM_MOUNT_Z + ARM_ROLLER_Z, c2[5].getZ(), 1e-6);
  }

  @Test
  void intakeRollerFollowsIntakePivotRotation() {
    // intakeRad=0（Up 收起）：intakeRot pitch=0，roller 偏移不旋转。
    Pose3d[] c = RobotVisualizer.computeComponents(0.0, Math.PI, 0.0, 0.0, 0.0, 0.0);
    assertEquals(INTAKE_MOUNT_X + INTAKE_ROLLER_X, c[6].getX(), 1e-6);
    assertEquals(INTAKE_MOUNT_Z + INTAKE_ROLLER_Z, c[6].getZ(), 1e-6);
    // centering 偏移。
    assertEquals(INTAKE_MOUNT_X + INTAKE_CENTERING_X, c[7].getX(), 1e-6);
    assertEquals(INTAKE_MOUNT_Z + INTAKE_CENTERING_Z, c[7].getZ(), 1e-6);
  }

  @Test
  void armRollerRotationFollowsParentAndLocalAxis() {
    // armRad=π/2（arm 水平）：armRot roll=π-π/2=π/2。armRollerRad=0.5（localX 旋转 0.5 rad）。
    // roller 旋转 = localX(0.5) rotateBy armRot = armRot * localX(0.5)。
    // 验证 roller 旋转的 X 分量（roll）= π/2，localX 旋转叠加在 parent 上。
    Pose3d[] c = RobotVisualizer.computeComponents(0.0, Math.PI / 2, 0.5, 0.0, 0.0, 0.0);
    var rot = c[5].getRotation();
    // parent roll=π/2，local roll=0.5，WPILib Rotation3d.rotateBy = other*this，复合 roll≈π/2+0.5。
    assertEquals(Math.PI / 2 + 0.5, rot.getX(), 1e-6);
  }

  @Test
  void intakeRollerRotationFollowsParentAndLocalAxis() {
    // intakeRad=0.3（pitch=0.3），intakeRollerRad=0.4（localY 旋转 0.4 rad）。
    Pose3d[] c = RobotVisualizer.computeComponents(0.0, Math.PI, 0.0, 0.3, 0.4, 0.0);
    var rot = c[6].getRotation();
    // parent pitch=0.3，local pitch=0.4，复合 pitch≈0.3+0.4。
    assertEquals(0.3 + 0.4, rot.getY(), 1e-6);
  }

  private static void assertAt(Pose3d pose, double x, double y, double z) {
    assertEquals(x, pose.getX(), 1e-9);
    assertEquals(y, pose.getY(), 1e-9);
    assertEquals(z, pose.getZ(), 1e-9);
  }
}
