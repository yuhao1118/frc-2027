// 仅测试宿主的世界装配和几何边界。整车驾驶及判据由 simAcceptance 直接验证。
// 自动路径由机器人选择。模拟器只接受物理条件和摆车点。
package combata.world;

import static org.junit.jupiter.api.Assertions.*;

import combata.installation.ChassisAssembly;
import combata.world.WorldOptions.Exercise;
import frc.robot.RobotVariant;
import frc.robot.field.FieldDefinition;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.List;
import java.util.Properties;
import layout.ArenaLayout;
import org.frcsim.physics.MujocoWorld;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import practice.Practice;

class WorldOptionsTest {
  private static final FieldDefinition PRACTICE = FieldDefinition.forWorld("practice");

  @Tag("world")
  @Test
  void requiresExplicitVehicleAndCompatibleField() {
    var reefscape = FieldDefinition.forWorld("2025");
    var props = new Properties();

    assertEquals(
        RobotVariant.STANDARD, WorldOptions.parse(Exercise.MANUAL, props, reefscape).variant());
    assertThrows(
        IllegalArgumentException.class,
        () -> WorldOptions.parse(Exercise.SUBZERO_LOAD, props, reefscape));

    props.setProperty("frc.sim.robot", "subzero-2025");
    assertEquals(
        RobotVariant.SUBZERO,
        WorldOptions.parse(Exercise.SUBZERO_LOAD, props, reefscape).variant());
    assertThrows(
        IllegalArgumentException.class,
        () -> WorldOptions.parse(Exercise.PASSAGE, props, reefscape));
    assertThrows(
        IllegalArgumentException.class,
        () -> WorldOptions.parse(Exercise.PATHFIND, props, reefscape));
    assertThrows(
        IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.MANUAL, props, PRACTICE));

    props.setProperty("frc.sim.robot", "anything");
    assertThrows(
        IllegalArgumentException.class,
        () -> WorldOptions.parse(Exercise.MANUAL, props, reefscape));
  }

  @Tag("world")
  @Test
  void manualWorldFollowsTheBuild() {
    assertSame(FieldDefinition.selected(), WorldOptions.read(Exercise.MANUAL).definition());
  }

  @Tag("world")
  @Test
  void softConesAndTemporaryBlocksHaveDifferentFootprints() {
    for (boolean blocked : List.of(false, true)) {
      try (var world = new MujocoWorld(PhysicsLoop.STEP)) {
        var layout = new ArenaLayout(Practice.LENGTH, Practice.WIDTH, world);
        Practice.build(layout, blocked);

        for (var cone : Practice.CONES) {
          layout.checkStart("cone", new Pose2d(cone.x(), cone.y(), Rotation2d.ZERO), .1, .1);
        }

        Runnable sprint =
            () -> layout.checkStart("sprint", new Pose2d(5.07, 1, Rotation2d.ZERO), .1, .1);

        if (blocked) {
          assertThrows(IllegalArgumentException.class, sprint::run);
        } else {
          sprint.run();
        }
      }
    }
  }

  @Tag("world")
  @Test
  void opticalChangesAreConfinedToTheirTrial() {
    var p = new Properties();
    p.setProperty("frc.sim.condition", "reverse");

    assertEquals("reverse", WorldOptions.parse(Exercise.VISION, p, PRACTICE).condition());
    assertThrows(
        IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.MANUAL, p, PRACTICE));
    assertThrows(
        IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.OPTICS, p, PRACTICE));

    p.setProperty("frc.sim.condition", "blind");

    assertThrows(
        IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.VISION, p, PRACTICE));
    assertEquals("blind", WorldOptions.parse(Exercise.OPTICS, p, PRACTICE).condition());
  }

  @Tag("world")
  @Test
  void selectsOnlyCompatibleWorlds() {
    for (String key : new String[] {"condition", "battery", "seed", "pose", "wheelGrip"}) {
      var invalid = new Properties();
      invalid.setProperty("frc.sim." + key, "invalid");

      assertThrows(
          IllegalArgumentException.class,
          () -> WorldOptions.parse(Exercise.MANUAL, invalid, PRACTICE),
          key);
    }
  }

  @Tag("world")
  @Test
  void pathfindingStartsAtTheSelectedWorldsDefaultPose() {
    var props = new Properties();
    var practice = WorldOptions.parse(Exercise.PATHFIND, props, PRACTICE);
    assertEquals(new Pose2d(5, 4, Rotation2d.ZERO), practice.initialPose());
    assertEquals(14, practice.definition().loadField().getTags().size());
    assertEquals(
        new Pose2d(1.2, 4, Rotation2d.ZERO),
        WorldOptions.parse(Exercise.THREE_POST, props, PRACTICE).initialPose());

    for (var expected :
        List.of(
            Fields.FRC_2024_CRESCENDO,
            Fields.FRC_2025_REEFSCAPE_WELDED,
            Fields.FRC_2026_REBUILT_WELDED)) {
      var definition = FieldDefinition.forWorld(expected.season);
      var options = WorldOptions.parse(Exercise.PATHFIND, props, definition);

      assertEquals(expected.name(), options.definition().layoutId());
      assertEquals(new Pose2d(2.25, 4.05, Rotation2d.ZERO), options.initialPose());
      assertEquals(
          options.initialPose(),
          WorldOptions.parse(Exercise.THREE_POST, props, definition).initialPose());
    }
  }

  @Tag("world")
  @Test
  void acceptsOnlyTheSelectedPowerExperiment() {
    var props = new Properties();
    var base = WorldOptions.parse(Exercise.POWER, props, PRACTICE);

    assertEquals("agm", base.battery());

    props.setProperty("frc.sim.condition", "partial");

    assertEquals("partial", WorldOptions.parse(Exercise.POWER, props, PRACTICE).condition());
    assertThrows(
        IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.GRIP, props, PRACTICE));

    props.setProperty("frc.sim.battery", "wpilib");
    assertThrows(
        IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.POWER, props, PRACTICE));
  }

  @Tag("world")
  @Test
  void physicalTiresDoNotChangeControlOrNominalChassis() {
    var config = DriveConfig.combatA();
    var defaults = WorldOptions.parse(Exercise.MANUAL, new Properties(), PRACTICE);

    assertEquals(100, defaults.frameClearanceMm());
    assertEquals(ChassisAssembly.nominal(config), WorldAssembly.chassis(config, defaults));

    var props = new Properties();
    props.setProperty("frc.sim.wheelGrip", "0.8");
    props.setProperty("frc.sim.wheelWearMm", "1");
    props.setProperty("frc.sim.frameClearanceMm", "44.45");

    for (var kind :
        List.of(
            Exercise.MANUAL, Exercise.GRIP, Exercise.POWER, Exercise.OPTICS, Exercise.CONTACT)) {
      var options = WorldOptions.parse(kind, props, PRACTICE);
      var spec = WorldAssembly.chassis(config, options);

      assertEquals(.96, spec.friction(), 1e-10);
      assertEquals(.0498, spec.wheelRadius(), 1e-10);
      assertEquals(44.45, options.frameClearanceMm());
      assertEquals(.2008, 10 * config.drive().wheelRadiusMeters() / spec.wheelRadius() - 10, .001);
      assertEquals(.0508, ChassisAssembly.nominal(config).wheelRadius(), 1e-10);
      assertEquals(1.2, ChassisAssembly.nominal(config).friction());
    }

    props.setProperty("frc.sim.condition", "heavy");
    assertEquals(
        46.2 * 1.2,
        WorldAssembly.chassis(config, WorldOptions.parse(Exercise.GRIP, props, PRACTICE)).massKg());

    props.setProperty("frc.sim.condition", "weak");
    assertEquals(.8, WorldOptions.parse(Exercise.POWER, props, PRACTICE).tires().grip());

    props.remove("frc.sim.condition");
    props.setProperty("frc.sim.wheelWearMm", "5");
    props.setProperty("frc.sim.wheelGrip", "0.0001");
    assertThrows(
        IllegalArgumentException.class,
        () -> WorldOptions.parse(Exercise.MANUAL, props, FieldDefinition.forWorld("2025")));

    props.remove("frc.sim.frameClearanceMm");

    for (String year : List.of("2024", "2025", "2026")) {
      var old = WorldOptions.parse(Exercise.MANUAL, props, FieldDefinition.forWorld(year));

      assertEquals(5, old.tires().wearMm());
      assertEquals(.0001, old.tires().grip());
    }
  }

  @Tag("world")
  @Test
  void rejectsInvalidTiresOrFrameBeforeRobotStartup() {
    for (String key : List.of("wheelGrip", "wheelWearMm", "frameClearanceMm")) {
      var props = new Properties();

      for (String value : List.of("", "NaN", "unknown", "Infinity", "-1")) {
        props.setProperty("frc.sim." + key, value);
        assertTrue(
            assertThrows(
                    IllegalArgumentException.class,
                    () -> WorldOptions.parse(Exercise.MANUAL, props, PRACTICE))
                .getMessage()
                .contains(key));
      }

      props.setProperty("frc.sim." + key, "1");
      assertDoesNotThrow(() -> WorldOptions.parse(Exercise.STANDARD, props, PRACTICE));
    }

    for (String pair :
        List.of(
            "wheelGrip=0",
            "wheelGrip=1.01",
            "wheelWearMm=5.01",
            "frameClearanceMm=0",
            "frameClearanceMm=1")) {
      var props = new Properties();
      props.setProperty("frc.sim.wheelWearMm", "1");
      var split = pair.split("=");
      props.setProperty("frc.sim." + split[0], split[1]);

      assertThrows(
          IllegalArgumentException.class,
          () -> WorldOptions.parse(Exercise.GRIP, props, PRACTICE),
          pair);
    }
  }

  @Tag("world")
  @Test
  void rejectsTiltedBumperAndPostsBeforeAnyDeviceExists() {

    for (String pose :
        new String[] {
          ".53,1,45",
          "8,4,45",
          "11.5,4,45",
          "13.5,4,0",
          "8,2.65,0",
          "NaN,2,0",
          "0,0,0,",
          "2,2,Infinity",
          "25,4,0"
        }) {
      var properties = new Properties();
      properties.setProperty("frc.sim.pose", pose);

      assertThrows(
          IllegalArgumentException.class,
          () -> place(WorldOptions.parse(Exercise.MANUAL, properties, PRACTICE)),
          pose);
    }

    for (String pose : new String[] {"11.5,4,0", "8,2.3,90", "8,5.7,180", "2,2,0", "15.2,4,45"}) {
      var properties = new Properties();
      properties.setProperty("frc.sim.pose", pose);
      place(WorldOptions.parse(Exercise.MANUAL, properties, PRACTICE));
    }
  }

  static void place(WorldOptions options) {
    var field = options.definition().loadField();
    var spec = ChassisAssembly.nominal(DriveConfig.combatA());

    try (var world = new MujocoWorld(PhysicsLoop.STEP)) {
      var layout = WorldAssembly.buildLayout(world, options, field);
      world.car("Robot", spec, WorldAssembly.place(layout, "Robot", options.initialPose(), spec));
      options
          .impactTrial()
          .ifPresent(
              trial ->
                  world.car(
                      "ImpactCar",
                      spec,
                      WorldAssembly.place(layout, "ImpactCar", trial.start(), spec)));
    }
  }
}
