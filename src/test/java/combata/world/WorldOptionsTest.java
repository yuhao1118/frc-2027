// 仅测试宿主的世界装配和几何边界。整车驾驶及判据由 simAcceptance 直接验证。
// 自动路径由机器人选择。模拟器只接受物理条件和摆车点。
package combata.world;

import static org.junit.jupiter.api.Assertions.*;

import combata.installation.ChassisAssembly;
import combata.world.WorldOptions.Exercise;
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
  void manualWorldFollowsTheBuild() {
    assertSame(FieldDefinition.selected(), WorldOptions.read(Exercise.MANUAL).definition());
  }

  @Tag("world")
  @Test
  void postsAlwaysBlockStartsAndOnlyTheClosedLaneBlocksTheSprint() {
    for (boolean blocked : List.of(false, true)) {
      try (var world = new MujocoWorld(PhysicsLoop.STEP)) {
        var layout = new ArenaLayout(Practice.LENGTH, Practice.WIDTH, world);
        Practice.build(layout, blocked);

        assertEquals(8, layout.markings().size());
        for (double x : List.of(6.259, 4.259, 2.259)) {
          var center = new Pose2d(x, -.9785, Rotation2d.ZERO);
          assertThrows(
              IllegalArgumentException.class, () -> layout.checkStart("Robot", center, .1, .1));
        }

        Runnable sprint =
            () -> layout.checkStart("sprint", new Pose2d(3.189, 3.0215, Rotation2d.PI), .1, .1);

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
    assertEquals(new Pose2d(3.259, .0215, Rotation2d.PI), practice.initialPose());
    assertEquals(14, practice.definition().loadField().getTags().size());
    assertEquals(
        new Pose2d(7.059, .0215, Rotation2d.PI),
        WorldOptions.parse(Exercise.THREE_POST, props, PRACTICE).initialPose());

    for (var expected :
        List.of(
            Fields.FRC_2024_CRESCENDO,
            Fields.FRC_2025_REEFSCAPE_WELDED,
            Fields.FRC_2026_REBUILT_WELDED)) {
      var definition = FieldDefinition.forWorld(expected.season);
      var options = WorldOptions.parse(Exercise.PATHFIND, props, definition);

      assertEquals(expected.name(), options.definition().layoutId());
      var field = expected.loadField();
      assertEquals(
          new Pose2d(
              field.getFieldLength() / 2 - 2.25, field.getFieldWidth() / 2 - 4.05, Rotation2d.PI),
          options.initialPose());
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
    assertEquals(ChassisAssembly.nominal(config), ChassisAssembly.build(config, defaults));

    var props = new Properties();
    props.setProperty("frc.sim.wheelGrip", "0.8");
    props.setProperty("frc.sim.wheelWearMm", "1");
    props.setProperty("frc.sim.frameClearanceMm", "44.45");

    for (var kind :
        List.of(
            Exercise.MANUAL, Exercise.GRIP, Exercise.POWER, Exercise.OPTICS, Exercise.CONTACT)) {
      var options = WorldOptions.parse(kind, props, PRACTICE);
      var spec = ChassisAssembly.build(config, options);

      var worn = spec.wheelDynamics();
      assertEquals(.96, worn.friction(), 1e-10);
      assertEquals(.0498, worn.radius(), 1e-10);
      assertEquals(44.45, options.frameClearanceMm());
      double nominalRadius = config.model().module().wheelRadiusMeters();
      assertEquals(.2008, 10 * nominalRadius / worn.radius() - 10, .001);

      var nominal = ChassisAssembly.nominal(config).wheelDynamics();
      assertEquals(.0508, nominal.radius(), 1e-10);
      assertEquals(1.2, nominal.friction());
    }

    props.setProperty("frc.sim.condition", "heavy");
    assertEquals(
        46.2 * 1.2,
        ChassisAssembly.build(config, WorldOptions.parse(Exercise.GRIP, props, PRACTICE)).massKg());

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
          "7.729,3.0215,-135",
          "0.259,0.0215,-135",
          "-3.241,0.0215,-135",
          "-5.241,0.0215,180",
          "0.259,1.3715,180",
          "NaN,2,0",
          "0,0,0,",
          "2,2,Infinity",
          "-16.741,0.0215,180"
        }) {
      var properties = new Properties();
      properties.setProperty("frc.sim.pose", pose);

      assertThrows(
          IllegalArgumentException.class,
          () -> place(WorldOptions.parse(Exercise.MANUAL, properties, PRACTICE)),
          pose);
    }

    for (String pose :
        new String[] {
          "-3.241,0.0215,180",
          "0.259,1.7215,-90",
          "0.259,-1.6785,0",
          "6.259,2.0215,180",
          "-6.941,0.0215,-135"
        }) {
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
