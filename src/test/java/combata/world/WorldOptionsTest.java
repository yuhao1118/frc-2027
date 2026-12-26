// 仅测试宿主的世界装配和几何边界。整车驾驶及判据由 simAcceptance 直接验证。
// 自动路径由机器人选择。模拟器只接受物理条件和摆车点。
package combata.world;

import static org.junit.jupiter.api.Assertions.*;

import combata.installation.ChassisAssembly;
import combata.world.WorldOptions.Exercise;
import frc.robot.field.FieldConstants;
import frc.robot.pathplanning.pathloader.ChoreoPathLoader;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.ArrayList;
import java.util.List;
import java.util.Properties;
import layout.ArenaLayout;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.physics.MujocoWorld.Pose;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import practice.Practice;
import practice.PracticeStart;

class WorldOptionsTest {
  static Properties practiceOptions() {
    var properties = new Properties();
    properties.setProperty("frc.field", "practice");
    return properties;
  }

  @Test
  void manualWorldFollowsTheBuildUnlessOverridden() {
    assertEquals(
        FieldConstants.DEFAULT_FIELD,
        WorldOptions.parse(Exercise.MANUAL, new Properties()).world());
    assertEquals("practice", WorldOptions.parse(Exercise.MANUAL, practiceOptions()).world());
  }

  @Test
  void softConesAndTemporaryBlocksHaveDifferentFootprints() {
    for (var exercise : List.of(Exercise.MANUAL, Exercise.BLOCKED, Exercise.COURSE_BLOCKED)) {
      try (var world = new MujocoWorld(PhysicsLoop.STEP)) {
        var layout = new ArenaLayout(Practice.LENGTH, Practice.WIDTH, world);
        Practice.build(layout, exercise == Exercise.BLOCKED, exercise == Exercise.COURSE_BLOCKED);
        for (var cone : Practice.CONES) {
          layout.checkStart("cone", new Pose2d(cone.x(), cone.y(), Rotation2d.ZERO), .1, .1);
        }
        Runnable straight =
            () -> layout.checkStart("straight", new Pose2d(3.22, 2, Rotation2d.ZERO), .1, .1);
        Runnable sprint =
            () -> layout.checkStart("sprint", new Pose2d(5.07, 1, Rotation2d.ZERO), .1, .1);
        if (exercise == Exercise.BLOCKED)
          assertThrows(IllegalArgumentException.class, straight::run);
        else straight.run();
        if (exercise == Exercise.COURSE_BLOCKED)
          assertThrows(IllegalArgumentException.class, sprint::run);
        else sprint.run();
      }
    }
  }

  @Test
  void courseOnlyPlacesTheVehicle() {
    var props = practiceOptions();
    props.setProperty("frc.sim.course", "sprint");
    var o = WorldOptions.parse(Exercise.COURSE_AUTO, props);
    assertEquals(2, o.initialPose().getX());
    assertEquals(1, o.initialPose().getY());
    assertThrows(
        IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.COURSE_CANCEL, props));
    props.setProperty("frc.sim.pose", "3,4,20");
    assertEquals(3, WorldOptions.parse(Exercise.MANUAL, props).initialPose().getX());
    props.setProperty("frc.sim.defender", "guard");
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.MANUAL, props));
  }

  @Test
  void shortCourseLoadsLocalTagsInTheSameWorldAndHonorsExplicitPlacement() {
    var props = practiceOptions();
    props.setProperty("frc.sim.course", "pathfind-short");
    var options = WorldOptions.parse(Exercise.STANDARD, props);
    assertTrue(options.shortCourse());
    assertEquals(Practice.VERSION, options.layoutId());
    assertEquals(new Pose2d(6.3, 3.1, Rotation2d.ZERO), options.initialPose());
    var field = options.definition().loadField();
    assertEquals(
        List.of(3, 4, 11, 12), field.getTags().stream().map(t -> t.getID()).sorted().toList());
    assertNotSame(field, options.definition().loadField());
    props.setProperty("frc.sim.pose", "5.7,3.1,0");
    assertEquals(5.7, WorldOptions.parse(Exercise.MANUAL, props).initialPose().getX());
    props.setProperty("frc.field", "2025");
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.MANUAL, props));
  }

  @Test
  void opticalChangesAreConfinedToTheirTrial() {
    var p = practiceOptions();
    p.setProperty("frc.sim.condition", "reverse");
    assertEquals("reverse", WorldOptions.parse(Exercise.VISION, p).condition());
    p.setProperty("frc.sim.trial", "high");
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.VISION, p));
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.MANUAL, p));
    p.setProperty("frc.sim.condition", "blind");
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.VISION, p));
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.OPTICS, p));
    p.remove("frc.sim.trial");
    assertEquals("blind", WorldOptions.parse(Exercise.OPTICS, p).condition());
    p.setProperty("frc.sim.trial", "unknown");
    p.setProperty("frc.sim.condition", "offset");
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.VISION, p));
  }

  @Test
  void selectsOnlyCompatibleWorlds() {
    var properties = practiceOptions();
    assertEquals("practice", WorldOptions.parse(Exercise.STANDARD, properties).world());
    properties.setProperty("frc.field", "phoenix");
    assertThrows(
        IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.GRIP, properties));
    for (String key :
        new String[] {
          "condition", "battery", "trial", "course", "defender", "seed", "pose", "wheelGrip"
        }) {
      var invalid = practiceOptions();
      invalid.setProperty("frc.sim." + key, "invalid");
      assertThrows(
          IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.MANUAL, invalid), key);
    }
  }

  @Test
  void pathfindingKeepsHistoricalWorldsSeparateFromPractice() {
    var props = practiceOptions();
    assertThrows(
        IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.PATHFIND, props));
    for (var expected :
        List.of(
            Fields.FRC_2024_CRESCENDO,
            Fields.FRC_2025_REEFSCAPE_WELDED,
            Fields.FRC_2026_REBUILT_WELDED)) {
      props.setProperty("frc.field", expected.season);
      props.setProperty("frc.sim.pose", "2.25,4.05,0");
      var options = WorldOptions.parse(Exercise.PATHFIND, props);
      assertEquals("sim-" + expected.name(), options.layoutId());
      assertEquals(2.25, options.initialPose().getX());
      assertThrows(
          IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.STANDARD, props));
    }
  }

  @Test
  void acceptsOnlyTheSelectedPowerExperiment() {
    var props = practiceOptions();
    var base = WorldOptions.parse(Exercise.POWER, props);
    assertEquals("agm", base.battery());
    props.setProperty("frc.sim.condition", "partial");
    assertEquals("partial", WorldOptions.parse(Exercise.POWER, props).condition());
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.GRIP, props));
    props.setProperty("frc.sim.battery", "wpilib");
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.POWER, props));
  }

  @Test
  void obstacleExportHasTheExpectedGatesAndEndpoints() {
    var path = new ChoreoPathLoader().load("practice-v3-6766-a-standard-obstacle").orElseThrow();
    assertEquals(3, path.getEvents("pass").size());
    assertEquals(1, path.getEvents("settle").size());
    assertEquals(5, path.samples().getFirst().x, 1e-4);
    assertEquals(15.2, path.samples().getLast().x, 1e-4);
  }

  @Test
  void everyPracticeExportStaysOnFlatGroundAwayFromObstacles() {
    try (var arena = new MujocoWorld(PhysicsLoop.STEP)) {
      var layout = new ArenaLayout(Practice.LENGTH, Practice.WIDTH, arena);
      Practice.build(layout, false, false);
      var repo = new ChoreoPathLoader();
      var routes = new ArrayList<String>();
      routes.add("standard-obstacle");
      var bumper = ChassisAssembly.nominal(DriveConfig.combatA()).bumper();
      for (var course : PracticeStart.values()) {
        routes.add("standard-" + course.id());
        routes.add("open-" + course.id());
      }
      for (var route : routes) {
        var path = repo.load("practice-v3-6766-a-" + route).orElseThrow();
        var previous = path.samples().getFirst();
        // 逐段检查车角最多走了多远。给每边额外留 2 cm，覆盖相邻采样之间的平移和旋转。
        for (double t = 0; t < path.getTotalTime() + PhysicsLoop.STEP; t += PhysicsLoop.STEP) {
          var p = path.sampleAt(Math.min(t, path.getTotalTime()), false).orElseThrow();
          double travel = Math.hypot(p.x - previous.x, p.y - previous.y);
          double turn = Math.abs(Math.IEEEremainder(p.heading - previous.heading, 2 * Math.PI));
          assertTrue(travel + turn * Math.hypot(bumper.length(), bumper.width()) / 2 < .02, route);
          arena.checkFootprint(
              path.name(),
              new Pose(p.x, p.y, p.heading),
              bumper.length() + .04,
              bumper.width() + .04);
          previous = p;
        }
      }
    }
  }

  @Test
  void physicalTiresDoNotChangeControlOrNominalChassis() {
    var config = DriveConfig.combatA();
    var defaults = WorldOptions.parse(Exercise.MANUAL, practiceOptions());
    assertEquals(100, defaults.frameClearanceMm());
    assertEquals(ChassisAssembly.nominal(config), WorldAssembly.chassis(config, defaults));
    var props = practiceOptions();
    props.setProperty("frc.sim.wheelGrip", "0.8");
    props.setProperty("frc.sim.wheelWearMm", "1");
    props.setProperty("frc.sim.frameClearanceMm", "44.45");
    for (var kind :
        List.of(
            Exercise.MANUAL, Exercise.GRIP, Exercise.POWER, Exercise.OPTICS, Exercise.CONTACT)) {
      var options = WorldOptions.parse(kind, props);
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
        WorldAssembly.chassis(config, WorldOptions.parse(Exercise.GRIP, props)).massKg());
    props.setProperty("frc.sim.condition", "weak");
    assertEquals(.8, WorldOptions.parse(Exercise.POWER, props).tires().grip());
    props.remove("frc.sim.condition");
    props.setProperty("frc.sim.wheelWearMm", "5");
    props.setProperty("frc.sim.wheelGrip", "0.0001");
    props.setProperty("frc.field", "2025");
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.MANUAL, props));
    props.remove("frc.sim.frameClearanceMm");
    for (String year : List.of("2024", "2025", "2026")) {
      props.setProperty("frc.field", year);
      var old = WorldOptions.parse(Exercise.MANUAL, props);
      assertEquals(5, old.tires().wearMm());
      assertEquals(.0001, old.tires().grip());
    }
  }

  @Test
  void aliasesApplyOnceAndCannotBeCombinedWithExplicitTires() {
    var config = DriveConfig.combatA();
    for (String alias : List.of("slick", "worn")) {
      var props = practiceOptions();
      props.setProperty("frc.sim.condition", alias);
      props.setProperty("frc.sim.frameClearanceMm", "69.85");
      var options = WorldOptions.parse(Exercise.GRIP, props);
      var car = WorldAssembly.chassis(config, options);
      assertEquals(69.85, options.frameClearanceMm());
      if (alias.equals("slick")) {
        assertEquals(.6, car.friction());
        assertEquals(.0508, car.wheelRadius(), 1e-10);
      } else {
        assertEquals(1.2, car.friction());
        assertEquals(.0508 * .98, car.wheelRadius(), 1e-10);
        assertEquals(1.016, options.tires().wearMm(), 1e-10);
      }
      for (String key : List.of("wheelGrip", "wheelWearMm")) {
        props.setProperty("frc.sim." + key, "1");
        assertThrows(
            IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.GRIP, props));
        props.setProperty("frc.sim.course", "sprint");
        assertThrows(
            IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.COURSE_AUTO, props));
        props.remove("frc.sim.course");
        props.remove("frc.sim." + key);
      }
    }
  }

  @Test
  void rejectsInvalidTiresOrFrameBeforeRobotStartup() {
    for (String key : List.of("wheelGrip", "wheelWearMm", "frameClearanceMm")) {
      var props = practiceOptions();
      for (String value : List.of("", "NaN", "unknown", "Infinity", "-1")) {
        props.setProperty("frc.sim." + key, value);
        assertTrue(
            assertThrows(
                    IllegalArgumentException.class,
                    () -> WorldOptions.parse(Exercise.MANUAL, props))
                .getMessage()
                .contains(key));
      }
      props.setProperty("frc.sim." + key, "1");
      assertDoesNotThrow(() -> WorldOptions.parse(Exercise.STANDARD, props));
      props.setProperty("frc.field", "phoenix");
      assertThrows(
          IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.MANUAL, props));
    }
    for (String pair :
        List.of(
            "wheelGrip=0",
            "wheelGrip=1.01",
            "wheelWearMm=5.01",
            "frameClearanceMm=0",
            "frameClearanceMm=1")) {
      var props = practiceOptions();
      props.setProperty("frc.sim.wheelWearMm", "1");
      var split = pair.split("=");
      props.setProperty("frc.sim." + split[0], split[1]);
      assertThrows(
          IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.GRIP, props), pair);
    }
  }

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
      var properties = practiceOptions();
      properties.setProperty("frc.sim.pose", pose);
      assertThrows(
          IllegalArgumentException.class,
          () -> place(WorldOptions.parse(Exercise.MANUAL, properties)),
          pose);
    }
    for (String pose : new String[] {"11.5,4,0", "8,2.3,90", "8,5.7,180", "2,2,0", "15.2,4,45"}) {
      var properties = practiceOptions();
      properties.setProperty("frc.sim.pose", pose);
      place(WorldOptions.parse(Exercise.MANUAL, properties));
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
