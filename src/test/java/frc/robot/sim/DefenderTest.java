// 验证对手的开局占地和训练区选点。实际驾驶、退让及供电由整车源日志复核。
// 对抗只在自由驾驶与指定验收出现，计分课程和原厂底盘保持无对手。
package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.sim.WorldOptions.Exercise;
import frc.robot.sim.WorldOptions.Opponent;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.List;
import java.util.Properties;
import org.frcsim.Arena;
import org.frcsim.Arena.Pose;
import org.frcsim.Arena.Velocity;
import org.frcsim.course.Course;
import org.frcsim.course.Obstacles;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

class DefenderTest {
  @Test
  void opponentIsExplicitAndSharesTheInitialCollisionTest() {
    var p = new Properties();
    assertEquals(Opponent.OFF, WorldOptions.parse(Exercise.MANUAL, p).opponent());
    p.setProperty("frc.sim.defender", "fixed");
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.MANUAL, p));
    p.setProperty("frc.sim.defender", "press");
    for (String name : List.of("practice", "2024", "2025", "2026")) {
      p.setProperty("frc.sim.world", name);
      assertDoesNotThrow(() -> new TrainingWorld(WorldOptions.parse(Exercise.MANUAL, p)));
      assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.FIELD, p));
      var home = DefenseZone.forWorld(name).home();
      p.setProperty("frc.sim.pose", home.getX() + "," + home.getY() + ",0");
      assertThrows(
          IllegalArgumentException.class,
          () -> new TrainingWorld(WorldOptions.parse(Exercise.MANUAL, p)));
      p.remove("frc.sim.pose");
    }
    p.setProperty("frc.sim.world", "phoenix");
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.MANUAL, p));
    p.setProperty("frc.sim.world", "practice");
    p.setProperty("frc.sim.pose", "10.91,4,0");
    assertDoesNotThrow(() -> new TrainingWorld(WorldOptions.parse(Exercise.MANUAL, p)));
    p.setProperty("frc.sim.pose", "10.91,4,45");
    assertThrows(
        IllegalArgumentException.class,
        () -> new TrainingWorld(WorldOptions.parse(Exercise.MANUAL, p)));
    p.remove("frc.sim.defender");
    assertDoesNotThrow(() -> new TrainingWorld(WorldOptions.parse(Exercise.MANUAL, p)));
  }

  @Test
  void practiceGuardReturnsAndPressDrivesAroundThePosts() {
    var zone = DefenseZone.forWorld("practice");
    assertEquals(zone.home(), zone.guard(new Translation2d(1, 7)));
    assertEquals(new Translation2d(10, 5.5), zone.guard(new Translation2d(9, 7)));
    assertEquals(new Translation2d(10, 2.5), zone.guard(new Translation2d(8, 1)));
    var destination = new Translation2d(15, 3.5);
    var north = zone.steer(zone.home(), destination);
    var east = zone.steer(north, destination);
    assertTrue(north.getX() < 10.5 && east.getX() > 14.5);
    for (var aim : List.of(north, east)) {
      assertTrue(aim.getY() - Chassis.WIDTH / 2 > Obstacles.NORTH.y() + Obstacles.NORTH.radius());
      assertTrue(
          aim.getY() + Chassis.WIDTH / 2 <= Obstacles.BUMP.y() - Obstacles.BUMP.width() / 2 + 1e-9);
    }
    assertEquals(destination, zone.steer(east, destination));
    var between = new Translation2d(11.24, 4.08);
    assertEquals(4, zone.steer(between, destination).getY());
    assertTrue(zone.steer(between, destination).getX() > 12);
    assertTrue(zone.steer(between, zone.home()).getX() < 11);
  }

  @Test
  void pressCrossesBetweenPostAndRampWithoutTouchingEither() {
    var world = new Properties();
    world.setProperty("frc.sim.defender", "press");
    var config = WorldOptions.parse(Exercise.MANUAL, world);
    var arena = practice();
    var spec = Chassis.nominal(DriveConfig.combatA());
    var target = arena.car("Robot", spec, new Pose(15, 4, 0));
    var defender = new Defender(arena, spec, config);
    while (arena.time() < 10) {
      defender.apply(arena.time(), true, target);
      var contacts = arena.step();
      var car = defender.finish(arena.time(), contacts).car();
      assertTrue(car.spatial().firstFault().isEmpty());
      assertEquals(15, car.groundedMask());
      assertEquals(0, car.spatial().origin().z(), 1e-8);
      assertTrue(contacts.isEmpty(), () -> "北绕碰撞 " + contacts);
      if (Math.abs(car.pose().x() - Obstacles.BUMP.x())
          <= (Chassis.LENGTH + Obstacles.BUMP.length()) / 2)
        assertTrue(
            car.pose().y() + Chassis.WIDTH / 2 < Obstacles.BUMP.y() - Obstacles.BUMP.width() / 2);
      if (car.pose().x() > 14.4) {
        assertTrue(car.pose().y() > Obstacles.NORTH.y());
        return;
      }
    }
    fail("未到末柱东侧");
  }

  @Test
  void startMustClearTheRampButAnotherCarCanPushUsOntoIt() {
    var arena = practice();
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

  private static Arena practice() {
    var arena = new Arena(ArenaModel.STEP);
    new ArenaLayout(Course.LENGTH, Course.WIDTH, arena).practice(false);
    return arena;
  }
}
