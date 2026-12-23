// 检查固定侧撞、追撞的开局占地和时序，普通驾驶没有测试车。
// 用真实刚体接触验证坡前静止的车能被推上直坡。
package frc.sim.combata;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.drive.DriveConfig;
import frc.sim.combata.WorldOptions.Exercise;
import frc.sim.combata.impact.ImpactCar;
import java.util.List;
import java.util.Properties;
import org.frcsim.course.ArenaLayout;
import org.frcsim.course.Course;
import org.frcsim.course.Obstacles;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.MujocoWorld.Velocity;
import org.junit.jupiter.api.Test;

class ImpactCarTest {
  @Test
  void testCarOnlyExistsForTheTwoFixedImpacts() {
    var p = new Properties();
    for (String name : List.of("practice", "2024", "2025", "2026")) {
      p.setProperty("frc.field", name);
      var manual = WorldOptions.parse(Exercise.MANUAL, p);
      assertTrue(manual.impactTrial().isEmpty());
      WorldOptionsTest.place(manual);
    }
    p.clear();
    for (var exercise : List.of(Exercise.CONTACT, Exercise.RAMP)) {
      assertTrue(WorldOptions.parse(exercise, p).impactTrial().isEmpty());
      if (exercise == Exercise.CONTACT) p.setProperty("frc.sim.condition", "side");
      else p.setProperty("frc.sim.condition", "push");
      var options = WorldOptions.parse(exercise, p);
      var start = options.impactTrial().orElseThrow().start();
      WorldOptionsTest.place(options);
      p.setProperty("frc.sim.pose", start.getX() + "," + start.getY() + ",0");
      assertThrows(
          IllegalArgumentException.class,
          () -> WorldOptionsTest.place(WorldOptions.parse(exercise, p)));
      p.clear();
    }
  }

  @Test
  void pushBrakesAtTheDeadlineAndRestartStartsANewRun() {
    try (var arena = practice()) {
      var spec = Chassis.nominal(DriveConfig.combatA());
      var body = arena.car("ImpactCar", spec, new Pose(7.5, 7.15, 0));
      var car = new ImpactCar(body, spec, ImpactCar.Trial.PUSH);
      arena.start();
      for (int i = 0; i <= 1602; i++) {
        car.apply(arena.time(), i != 1601, PhysicsLoop.STEP);
        arena.step();
        var frame = car.afterStep();
        if (i == 1599 || i == 1602) assertEquals(3, frame.request().getX());
        if (i == 1600 || i == 1601) assertEquals(0, frame.request().getNorm());
        if (i == 1601) assertEquals(0, frame.wheelTorqueNm());
        if (i == 1602) assertEquals(0, frame.elapsedSeconds());
      }
    }
  }

  @Test
  void startMustClearTheRampButAnotherCarCanPushUsOntoIt() {
    try (var arena = practice()) {
      var spec = Chassis.nominal(DriveConfig.combatA());
      double y = Obstacles.BUMP.y();
      assertThrows(
          IllegalArgumentException.class, () -> arena.car("Blocked", spec, new Pose(11, y, 0)));
      var passive = arena.car("Parked", spec, new Pose(10.96, y, 0));
      arena.car("Pusher", spec, new Pose(9.85, y, 0), new Velocity(3.4, 0, 0));
      boolean pushed = false;
      while (arena.time() < 1.0) {
        var contacts = arena.step();
        for (var c : contacts) {
          assertTrue(c.involves("Parked") && c.involves("Pusher"));
          if (c.normalImpulse() > 0) pushed = true;
        }
        var car = passive.state();
        assertTrue(car.spatial().firstFault().isEmpty());
        if (car.spatial().origin().z() > .02 && car.spatial().pitch() < -.03) {
          assertTrue(pushed);
          return;
        }
      }
      fail("另一辆车未将停着的车推上坡");
    }
  }

  private static MujocoWorld practice() {
    var arena = new MujocoWorld(PhysicsLoop.STEP);
    new ArenaLayout(Course.LENGTH, Course.WIDTH, arena).practice(false, false);
    return arena;
  }

  @Test
  void sideImpactIsOptInOnReefscape() {
    var props = new Properties();
    props.setProperty("frc.field", "2025");
    props.setProperty("frc.sim.robot", "subzero-2025");
    for (var exercise :
        List.of(
            Exercise.SUBZERO_HANDOFF,
            Exercise.SUBZERO_LOAD,
            Exercise.SUBZERO_VISION,
            Exercise.SUBZERO_ENDURANCE)) {
      var options = WorldOptions.parse(exercise, props);
      assertTrue(options.impactTrial().isEmpty());
      WorldOptionsTest.place(options);
    }
    var impact = WorldOptions.parse(Exercise.SUBZERO_IMPACT, props);
    assertEquals(ImpactCar.Trial.SIDE, impact.impactTrial().orElseThrow());
    WorldOptionsTest.place(impact);
    props.setProperty("frc.sim.pose", "6.2,1.6,0");
    assertThrows(
        IllegalArgumentException.class,
        () -> WorldOptionsTest.place(WorldOptions.parse(Exercise.SUBZERO_IMPACT, props)));
  }
}
