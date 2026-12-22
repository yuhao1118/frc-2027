// 验证对手的开局占地和训练区选点。实际驾驶、退让及供电由整车源日志复核。
// 对抗只在自由驾驶与指定验收出现，其余启动场景默认无对手。
package frc.sim.combata;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.drive.DriveConfig;
import frc.sim.combata.WorldOptions.Exercise;
import java.util.List;
import java.util.Properties;
import org.frcsim.course.ArenaLayout;
import org.frcsim.course.Course;
import org.frcsim.course.DefenseZone;
import org.frcsim.course.Obstacles;
import org.frcsim.defense.Defender;
import org.frcsim.defense.Defender.Opponent;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.physics.MujocoWorld.Point;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.MujocoWorld.Velocity;
import org.junit.jupiter.api.Test;

class DefenderTest {
  @Test
  void opponentIsExplicitAndSharesTheInitialCollisionTest() {
    var p = new Properties();
    assertEquals(Opponent.OFF, WorldOptions.parse(Exercise.MANUAL, p).opponent());
    p.setProperty("frc.sim.defender", "fixed");
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.MANUAL, p));
    p.setProperty("frc.sim.defender", "press");
    for (String name : List.of("practice", "2024", "2025", "2026")) {
      p.setProperty("frc.field", name);
      assertDoesNotThrow(() -> WorldOptionsTest.place(WorldOptions.parse(Exercise.MANUAL, p)));
      assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.FIELD, p));
      var home = DefenseZone.forWorld(name).home();
      p.setProperty("frc.sim.pose", home.x() + "," + home.y() + ",0");
      assertThrows(
          IllegalArgumentException.class,
          () -> WorldOptionsTest.place(WorldOptions.parse(Exercise.MANUAL, p)));
      p.remove("frc.sim.pose");
    }
    p.setProperty("frc.field", "phoenix");
    assertThrows(IllegalArgumentException.class, () -> WorldOptions.parse(Exercise.MANUAL, p));
    p.setProperty("frc.field", "practice");
    p.setProperty("frc.sim.pose", "10.91,4,0");
    assertDoesNotThrow(() -> WorldOptionsTest.place(WorldOptions.parse(Exercise.MANUAL, p)));
    p.setProperty("frc.sim.pose", "10.91,4,45");
    assertThrows(
        IllegalArgumentException.class,
        () -> WorldOptionsTest.place(WorldOptions.parse(Exercise.MANUAL, p)));
    p.remove("frc.sim.defender");
    assertDoesNotThrow(() -> WorldOptionsTest.place(WorldOptions.parse(Exercise.MANUAL, p)));
  }

  @Test
  void practiceGuardReturnsAndPressDrivesAroundThePosts() {
    var zone = DefenseZone.forWorld("practice");
    assertEquals(zone.home(), zone.guard(new Point(1, 7)));
    assertEquals(new Point(10, 5.5), zone.guard(new Point(9, 7)));
    assertEquals(new Point(10, 2.5), zone.guard(new Point(8, 1)));
    var destination = new Point(15, 3.5);
    var north = zone.steer(zone.home(), destination);
    var east = zone.steer(north, destination);
    assertTrue(north.x() < 10.5 && east.x() > 14.5);
    for (var aim : List.of(north, east)) {
      assertTrue(aim.y() - Chassis.WIDTH / 2 > Obstacles.NORTH.y() + Obstacles.NORTH.radius());
      assertTrue(
          aim.y() + Chassis.WIDTH / 2 <= Obstacles.BUMP.y() - Obstacles.BUMP.width() / 2 + 1e-9);
    }
    assertEquals(destination, zone.steer(east, destination));
    var between = new Point(11.24, 4.08);
    assertEquals(4, zone.steer(between, destination).y());
    assertTrue(zone.steer(between, destination).x() > 12);
    assertTrue(zone.steer(between, zone.home()).x() < 11);
  }

  @Test
  void pressCrossesBetweenPostAndRampWithoutTouchingEither() {
    var world = new Properties();
    world.setProperty("frc.sim.defender", "press");
    var config = WorldOptions.parse(Exercise.MANUAL, world);
    try (var arena = practice()) {
      var spec = Chassis.nominal(DriveConfig.combatA());
      var target = arena.car("Robot", spec, new Pose(15, 4, 0));
      var home = config.defenderStart();
      var other = arena.car("Defender", spec, new Pose(home.getX(), home.getY(), 0));
      var defender =
          new Defender(
              other, spec, config.opponent(), DefenseZone.forWorld("practice"), PhysicsLoop.STEP);
      while (arena.time() < 10) {
        defender.apply(arena.time(), true, target);
        var contacts = arena.step();
        var car = defender.finish(arena.time(), contacts).car();
        assertTrue(car.spatial().firstFault().isEmpty());
        if (arena.time() > .01) assertEquals(15, car.groundedMask());
        assertEquals(0, car.spatial().origin().z(), .001);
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
}
