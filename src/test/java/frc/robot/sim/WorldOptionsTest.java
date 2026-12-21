// 仅测试宿主的世界装配和几何边界。整车驾驶及判据由 simAcceptance 直接验证。
// 保证未选择新模型的路径不需要训练场参数。
package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.CourseField;
import frc.robot.field.FieldAssembly;
import frc.robot.sim.WorldOptions.Exercise;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.List;
import java.util.Properties;
import org.frcsim.course.Course;
import org.junit.jupiter.api.Test;

class WorldOptionsTest {
  @Test
  void onlyTheSelectedCourseMayRun() {
    var props = new Properties();
    props.setProperty("frc.sim.world", "course");
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.MANUAL, props));
    props.setProperty("frc.sim.world", "practice");
    props.setProperty("frc.sim.course", "sprint");
    var o = WorldOptions.parse(Exercise.COURSE_AUTO, props);
    assertEquals("standard", o.pace());
    assertEquals(4.25, o.initialPose().getX());
    assertEquals(10.75, o.initialPose().getY());
    assertThrows(
        IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.COURSE_CANCEL, props));
    for (String pair :
        List.of(
            "course=sprint-v2", "pace=fast", "defender=guard", "world=course", "pose=.47,2.5,45")) {
      var invalid = new Properties();
      invalid.putAll(props);
      var kv = pair.split("=");
      invalid.setProperty("frc.sim." + kv[0], kv[1]);
      assertThrows(
          IllegalArgumentException.class,
          () -> new TrainingWorld(WorldOptions.parse(Exercise.MANUAL, invalid)),
          pair);
    }
    props.remove("frc.sim.course");
    props.setProperty("frc.sim.world", "practice");
    props.setProperty("frc.sim.pace", "standard");
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.MANUAL, props));
  }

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
  void acceptsOnlyTheSelectedPowerExperiment() {
    var props = new Properties();
    var base = WorldOptions.parse(Exercise.POWER, props);
    assertEquals("agm", base.battery());
    assertEquals("together", base.loadTiming());
    props.setProperty("frc.sim.loadTiming", "stagger");
    props.setProperty("frc.sim.condition", "partial");
    assertEquals("stagger", WorldOptions.parse(Exercise.POWER, props).loadTiming());
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.GRIP, props));
    props.setProperty("frc.sim.battery", "wpilib");
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.POWER, props));
    props.clear();
    props.setProperty("frc.sim.battery", "agm");
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.LEGACY, props));
  }

  @Test
  void rejectsTiltedBumperAndPostsBeforeAnyDeviceExists() {
    var config = DriveConfig.combatA();
    try (var field = FieldAssembly.start(Course.VERSION, CourseField.create())) {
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
