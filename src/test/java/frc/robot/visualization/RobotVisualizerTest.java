// 验证 RobotVisualizer 算出的 5 项纯 robot-relative 组件位姿随电梯高度变化的契约。
// 不启动 HAL/Logger，只测纯函数 computeComponents；不消费 FusedPose/modulePositions。
package frc.robot.visualization;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;

/** 组件数组坐标与 spec §3.6 表的 robot-relative 级联规则一致。 */
class RobotVisualizerTest {
  private static final double MOUNT_X = -0.18;
  private static final double MOUNT_Z = 0.10;
  private static final double ARM_DX = 0.0889;
  private static final double ARM_DZ = 0.22225;
  private static final double SIDE_X = -0.3302;
  private static final double SIDE_Z = 0.17145;

  @Test
  void fiveComponentsAtZeroHeightMatchFixedMounts() {
    Pose3d[] c = RobotVisualizer.computeComponents(0.0);
    assertEquals(5, c.length);
    // base 位姿不进数组：5 项全是组件，无重复 base 字段。
    assertEquals(MOUNT_X, c[0].getX(), 1e-9);
    assertEquals(0, c[0].getY(), 1e-9);
    assertEquals(MOUNT_Z, c[0].getZ(), 1e-9);
    // h=0 时一级与底座重合、滑块到底座顶部。
    assertEquals(MOUNT_Z, c[1].getZ(), 1e-9);
    assertEquals(MOUNT_Z, c[2].getZ(), 1e-9);
    // 主臂在底座之上固定偏移。
    assertEquals(MOUNT_X + ARM_DX, c[3].getX(), 1e-9);
    assertEquals(MOUNT_Z + ARM_DZ, c[3].getZ(), 1e-9);
    // 侧面机构绝对，不随 h。
    assertEquals(SIDE_X, c[4].getX(), 1e-9);
    assertEquals(SIDE_Z, c[4].getZ(), 1e-9);
  }

  @Test
  void stagesRiseWithHeightAndSideMechanismStaysFixed() {
    double h = 0.5;
    Pose3d[] c = RobotVisualizer.computeComponents(h);
    // 一级伸缩到 h/2、滑块到 h、主臂随 h 上升；侧面机构绝对不动。
    assertEquals(MOUNT_Z + h / 2, c[1].getZ(), 1e-9);
    assertEquals(MOUNT_Z + h, c[2].getZ(), 1e-9);
    assertEquals(MOUNT_Z + ARM_DZ + h, c[3].getZ(), 1e-9);
    assertEquals(SIDE_Z, c[4].getZ(), 1e-9);
    assertEquals(SIDE_X, c[4].getX(), 1e-9);
  }

  @Test
  void rotationsAreIdentitySoAssetsConfigHandlesAxisTransform() {
    Pose3d[] c = RobotVisualizer.computeComponents(0.3);
    // 组件 rotation 保持 identity，raw 轴转由 assets config 处理，不在此乘旋转。
    for (Pose3d p : c) {
      assertEquals(0, p.getRotation().getX(), 1e-12);
      assertEquals(0, p.getRotation().getY(), 1e-12);
      assertEquals(0, p.getRotation().getZ(), 1e-12);
    }
  }
}
