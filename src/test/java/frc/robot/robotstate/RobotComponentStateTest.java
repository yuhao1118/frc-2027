// 验证九个机器人相对组件的父变换、装配零位与分级运动。
// 不启动 HAL；除 update 的用例外只测纯函数 computeComponents。
package frc.robot.robotstate;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

/** 组件数组坐标与坐标配置文档「机器人可视化组件坐标」表的装配点一致。 */
class RobotComponentStateTest {
  private static final double ARM_MOUNT_X = 0.0889;
  private static final double ARM_MOUNT_Z = 0.22225;
  private static final double INTAKE_MOUNT_X = 0.3302;
  private static final double INTAKE_MOUNT_Z = 0.17145;
  private static final double ARM_ROLLER_NEAR_X = 0.0597035382;
  private static final double ARM_ROLLER_FAR_X = 0.2451235382;
  private static final double ARM_ROLLER_Z = 0.5334;
  private static final double INTAKE_ROLLER_X = -0.163213577526087;
  private static final double INTAKE_ROLLER_Z = 0.25552038606502103;
  private static final double INTAKE_CENTERING_X = -0.014559346073914015;
  private static final double INTAKE_CENTERING_Z = 0.23578457422380306;

  @Test
  void nineComponentsAtZeroHeightMatchAssemblyPoints() {
    Pose3d[] c = RobotComponentState.computeComponents(0.0);
    assertEquals(9, c.length);
    // h=0 时电梯底座、一级、滑块都落在原点。
    assertAt(c[0], 0, 0, 0);
    assertAt(c[1], 0, 0, 0);
    assertAt(c[2], 0, 0, 0);
    // 手臂支架与两组轮组。
    assertAt(c[3], ARM_MOUNT_X, 0, ARM_MOUNT_Z);
    assertAt(c[5], ARM_MOUNT_X + ARM_ROLLER_NEAR_X, 0, ARM_MOUNT_Z + ARM_ROLLER_Z);
    assertAt(c[8], ARM_MOUNT_X + ARM_ROLLER_FAR_X, 0, ARM_MOUNT_Z + ARM_ROLLER_Z);
    // intake 侧板与两组滚筒。
    assertAt(c[4], INTAKE_MOUNT_X, 0, INTAKE_MOUNT_Z);
    assertAt(c[6], INTAKE_MOUNT_X + INTAKE_ROLLER_X, 0, INTAKE_MOUNT_Z + INTAKE_ROLLER_Z);
    assertAt(c[7], INTAKE_MOUNT_X + INTAKE_CENTERING_X, 0, INTAKE_MOUNT_Z + INTAKE_CENTERING_Z);
  }

  @Test
  void elevatorStagesAndArmRiseWithHeightWhileIntakeStaysFixed() {
    double h = 0.5;
    Pose3d[] c = RobotComponentState.computeComponents(h);
    // 一级升到 h/2、滑块升到 h。
    assertAt(c[0], 0, 0, 0);
    assertAt(c[1], 0, 0, h / 2);
    assertAt(c[2], 0, 0, h);
    // 装在滑块上的手臂支架和轮组随 h 上升，水平位置不变。
    assertAt(c[3], ARM_MOUNT_X, 0, ARM_MOUNT_Z + h);
    assertAt(c[5], ARM_MOUNT_X + ARM_ROLLER_NEAR_X, 0, ARM_MOUNT_Z + ARM_ROLLER_Z + h);
    assertAt(c[8], ARM_MOUNT_X + ARM_ROLLER_FAR_X, 0, ARM_MOUNT_Z + ARM_ROLLER_Z + h);
    // intake 整组固定在底盘上，不随 h。
    assertAt(c[4], INTAKE_MOUNT_X, 0, INTAKE_MOUNT_Z);
    assertAt(c[6], INTAKE_MOUNT_X + INTAKE_ROLLER_X, 0, INTAKE_MOUNT_Z + INTAKE_ROLLER_Z);
    assertAt(c[7], INTAKE_MOUNT_X + INTAKE_CENTERING_X, 0, INTAKE_MOUNT_Z + INTAKE_CENTERING_Z);
  }

  @Test
  void rotationsAreIdentitySoAssetsConfigHandlesAxisTransform() {
    Pose3d[] c = RobotComponentState.computeComponents(0.3);
    // 组件 rotation 保持 identity，raw 轴转由 assets config 处理，不在此乘旋转。
    for (Pose3d p : c) {
      assertEquals(0, p.getRotation().getX(), 1e-12);
      assertEquals(0, p.getRotation().getY(), 1e-12);
      assertEquals(0, p.getRotation().getZ(), 1e-12);
    }
  }

  @Test
  void updateStoresComponentsForTheCurrentHeight() {
    var height = new double[] {0};
    var state = new RobotComponentState(() -> height[0]);
    // 更新之前按电梯高度 0 组装。
    assertAt(state.getComponents()[2], 0, 0, 0);

    height[0] = 0.5;
    state.update();
    assertAt(state.getComponents()[2], 0, 0, 0.5);
    assertAt(state.getComponents()[4], INTAKE_MOUNT_X, 0, INTAKE_MOUNT_Z);

    // 返回的是副本，修改它不影响状态里保存的组件位姿。
    state.getComponents()[2] = new Pose3d();
    assertAt(state.getComponents()[2], 0, 0, 0.5);
  }

  private static void assertAt(Pose3d pose, double x, double y, double z) {
    assertEquals(x, pose.getX(), 1e-9);
    assertEquals(y, pose.getY(), 1e-9);
    assertEquals(z, pose.getZ(), 1e-9);
  }

  @Test
  void independentSlidesAndLocalRollerAxesFollowTheCorrectParents() {
    var c = RobotComponentState.computeComponents(.38, .77, Math.PI / 2, .3, Math.PI / 2, .5, -.1);
    assertAt(c[1], 0, 0, .38);
    assertAt(c[2], 0, 0, .77);
    assertAt(c[3], ARM_MOUNT_X, 0, ARM_MOUNT_Z + .77);
    assertAt(c[5], ARM_MOUNT_X + ARM_ROLLER_NEAR_X, -ARM_ROLLER_Z, ARM_MOUNT_Z + .77);
    assertAt(c[8], ARM_MOUNT_X + ARM_ROLLER_FAR_X, -ARM_ROLLER_Z, ARM_MOUNT_Z + .77);
    assertAt(c[6], INTAKE_MOUNT_X + INTAKE_ROLLER_Z, 0, INTAKE_MOUNT_Z - INTAKE_ROLLER_X);
    assertAt(c[7], INTAKE_MOUNT_X + INTAKE_CENTERING_Z, 0, INTAKE_MOUNT_Z - INTAKE_CENTERING_X);
    assertEquals(new Rotation3d(Math.PI / 2, 0, 0), c[3].getRotation());
    assertEquals(new Rotation3d(0, .3, 0), c[5].relativeTo(c[3]).getRotation());
    assertEquals(new Rotation3d(0, -.3, 0), c[8].relativeTo(c[3]).getRotation());
    assertEquals(new Rotation3d(0, .5, 0), c[6].relativeTo(c[4]).getRotation());
    assertEquals(new Rotation3d(0, -.1, 0), c[7].relativeTo(c[4]).getRotation());
  }
}
