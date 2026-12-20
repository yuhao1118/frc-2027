// 核对 6766 的 MK4i 和 12429 的原有底盘配置，防止两套参数互相覆盖。
// 测试读取 A/B 模型不创建运动设备，不依赖运行模式解析。
package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.generated.TunerConstants12429;
import frc.robot.generated.TunerConstants6766;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.lights.LightsConfig;
import frc.robot.subsystems.vision.VisionConfig;
import java.util.List;
import org.junit.jupiter.api.Test;

class RobotIdentityTest {
  @Test
  void combatAUsesMk4iGeometryAndClassicCan() {
    var config = DriveConfig.combatA();
    assertEquals("6766-A", config.id());
    var model = config.drive();
    assertEquals("KrakenX60", model.motor());
    assertEquals(46.2, model.massKg());
    assertEquals(10.11099365, model.inertiaKgMetersSquared());
    assertEquals(1.2, model.friction());
    assertFalse(model.proLicensed());
    assertFalse(model.canFd());
    assertEquals(100, model.odometryHz());
    assertEquals(0.0508, model.wheelRadiusMeters(), 1e-12);
    assertEquals(6.122448979591837, model.driveRatio(), 1e-12);
    assertEquals(21.428571428571427, model.steerRatio(), 1e-12);
    assertEquals(3.5714285714285716, model.couplingRatio(), 1e-12);
    assertEquals(60, model.slipCurrentAmps());
    var modules =
        List.of(
            TunerConstants6766.FrontLeft,
            TunerConstants6766.FrontRight,
            TunerConstants6766.BackLeft,
            TunerConstants6766.BackRight);
    assertEquals(modules.size(), model.locations().size());
    for (int i = 0; i < modules.size(); i++) {
      assertEquals(modules.get(i).LocationX, model.locations().get(i).getX());
      assertEquals(modules.get(i).LocationY, model.locations().get(i).getY());
    }

    // 纯旋转时轮周速度达到标称上限，转向速率仍沿用原模型。
    assertEquals(5.21, model.maxVelocity(), 1e-12);
    assertEquals(5.21, model.maxModuleVelocity(), 1e-12);
    assertEquals(5.21 / Math.hypot(0.301361, 0.301361), model.maxOmega(), 1e-12);
    assertEquals(12, model.maxSteerRate());
    assertEquals(3, VisionConfig.combatA().cameras().size());
    assertEquals(3, LightsConfig.combatA().regions().size());
  }

  @Test
  void combatBKeepsOriginalGeometryAndProSettings() {
    var config = DriveConfig.combatB();
    assertEquals("12429-B", config.id());
    var model = config.drive();
    assertEquals("KrakenX60", model.motor());
    assertEquals(46.2, model.massKg());
    assertEquals(10.11099365, model.inertiaKgMetersSquared());
    assertTrue(model.proLicensed());
    assertTrue(model.canFd());
    assertEquals(250, model.odometryHz());
    assertEquals(1.96 * 0.0254, model.wheelRadiusMeters(), 1e-12);
    assertEquals(6.026785714285714, model.driveRatio(), 1e-12);
    assertEquals(26.09090909090909, model.steerRatio(), 1e-12);
    assertEquals(3.857142857, model.couplingRatio(), 1e-12);
    assertEquals(4, model.maxVelocity());
    assertEquals(5.12, model.maxModuleVelocity());
    assertEquals(6, model.maxOmega());
    assertEquals(5.12, TunerConstants12429.FrontLeft.SpeedAt12Volts);
    assertEquals(12, TunerConstants12429.FrontLeft.EncoderId);
    assertEquals(0.18677, TunerConstants12429.FrontLeft.EncoderOffset, 1e-12);
    assertEquals(0.15965973333333333, TunerConstants12429.FrontLeft.DriveMotorGains.kP, 1e-12);
    assertEquals(2.501277226446281, TunerConstants12429.FrontLeft.SteerMotorGains.kV, 1e-12);
    assertEquals(TunerConstants12429.BackRight.LocationY, model.locations().get(3).getY());
    assertEquals(3, LightsConfig.combatB().regions().size());
  }
}
