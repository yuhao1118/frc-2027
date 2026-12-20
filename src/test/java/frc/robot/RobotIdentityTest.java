// 核对同一台测试底盘的两个队号入口和实测参数。
// 测试读取 A/B 模型不创建运动设备，不依赖运行模式解析。
package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.generated.TunerConstants6766;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.lights.LightsConfig;
import frc.robot.subsystems.vision.VisionConfig;
import java.util.List;
import org.junit.jupiter.api.Test;

class RobotIdentityTest {
  @Test
  void testChassisUsesCalibratedGeometryAndClassicCan() {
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
  void teamIdentitiesShareOneChassis() {
    var combatA = DriveConfig.combatA();
    var combatB = DriveConfig.combatB();
    assertEquals("6766-A", combatA.id());
    assertEquals("12429-B", combatB.id());
    assertEquals(combatA.calibrationVersion(), combatB.calibrationVersion());
    assertEquals(combatA.drive(), combatB.drive());
    assertEquals(3, LightsConfig.combatB().regions().size());
  }
}
