// 仅测试宿主的世界装配和几何边界。整车驾驶及判据由 simAcceptance 直接验证。
// 保证未选择新模型的路径不需要训练场参数。
package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldAssembly;
import frc.robot.sim.WorldOptions.Exercise;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.Properties;
import org.junit.jupiter.api.Test;

class WorldOptionsTest {
  @Test
  void selectsOnlyCompatibleWorlds() {
    var properties = new Properties();
    assertEquals("phoenix", WorldOptions.parse(Exercise.LEGACY, properties).world());
    assertEquals("practice", WorldOptions.parse(Exercise.MANUAL, properties).world());
    properties.setProperty("frc.sim.world", "practice");
    assertThrows(
        IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.LEGACY, properties));
    properties.setProperty("frc.sim.world", "phoenix");
    assertThrows(
        IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.GRIP, properties));
    for (String key :
        new String[] {
          "condition",
          "battery",
          "trial",
          "pace",
          "loadTiming",
          "course",
          "defender",
          "seed",
          "pose",
          "world"
        }) {
      var invalid = new Properties();
      invalid.setProperty("frc.sim." + key, "invalid");
      assertThrows(
          IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.MANUAL, invalid), key);
    }
  }

  @Test
  void rejectsTiltedBumperAndPostsBeforeAnyDeviceExists() {
    var config = DriveConfig.combatA();
    try (var field = FieldAssembly.start(FieldAssembly.PRACTICE)) {
      for (String pose :
          new String[] {
            ".53,1,45", "8,4,45", "11.9,4,0", "8,2,0", "NaN,2,0", "0,0,0,", "2,2,Infinity", "25,4,0"
          }) {
        var properties = new Properties();
        properties.setProperty("frc.sim.pose", pose);
        assertThrows(
            IllegalArgumentException.class,
            () ->
                new TrainingWorld(WorldOptions.parse(Exercise.MANUAL, properties))
                    .drive(config, field.field()),
            pose);
      }
      for (String pose : new String[] {"8,4,0", "8,.85,90", "8,7.15,180", "2,2,0", "14.3,4,45"}) {
        var properties = new Properties();
        properties.setProperty("frc.sim.pose", pose);
        var training =
            new TrainingWorld(WorldOptions.parse(Exercise.MANUAL, properties))
                .drive(config, field.field());
        assertNotNull(training.factory());
      }
    }
  }
}
