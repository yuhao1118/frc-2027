// 检查固定侧撞、追撞的开局占地和时序，普通驾驶没有测试车。
// 用真实刚体接触验证坡前静止的车能被推上直坡。
package combata.world;

import static org.junit.jupiter.api.Assertions.*;

import combata.impact.ImpactCar;
import combata.installation.ChassisAssembly;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.Collections;
import layout.ArenaLayout;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.physics.MujocoWorld.Phase;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.MujocoWorld.Velocity;
import org.frcsim.physics.SwerveChassis.Input;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import practice.Obstacles;
import practice.Practice;

class ImpactCarTest {
  @Tag("world")
  @Test
  void pushBrakesAtTheDeadlineAndRestartStartsANewRun() {
    try (var arena = practice()) {
      var spec = ChassisAssembly.nominal(DriveConfig.combatA());
      var body = arena.car("ImpactCar", spec, new Pose(.759, -3.1285, Math.PI));
      var car = new ImpactCar(body, spec, ImpactCar.Trial.PUSH);

      arena.start();

      for (int i = 0; i <= 1602; i++) {
        car.apply(arena.time(), i != 1601, PhysicsLoop.STEP);
        arena.step();
        var frame = car.afterStep();

        if (i == 1599 || i == 1602) {
          assertEquals(-3, frame.request().getX());
        }

        if (i == 1600 || i == 1601) {
          assertEquals(0, frame.request().getNorm());
        }

        if (i == 1601) {
          assertEquals(0, frame.wheelTorqueNm());
        }

        if (i == 1602) {
          assertEquals(0, frame.elapsedSeconds());
        }
      }
    }
  }

  @Tag("world")
  @Test
  void startMustClearTheRampButAnotherCarCanPushUsOntoIt() {
    try (var arena = practice()) {
      var spec = ChassisAssembly.nominal(DriveConfig.combatA());
      double y = Obstacles.BUMP.y();

      assertThrows(
          IllegalArgumentException.class,
          () -> arena.car("Blocked", spec, new Pose(-2.741, y, Math.PI)));

      var passive = arena.car("Parked", spec, new Pose(-2.701, y, Math.PI));
      arena.car("Pusher", spec, new Pose(-1.591, y, Math.PI), new Velocity(-3.4, 0, 0));
      boolean pushed = false;

      while (arena.time() < 1.0) {
        var contacts = arena.step();

        for (var c : contacts) {
          assertTrue(c.involves("Parked") && c.involves("Pusher"));

          if (c.normalImpulse() > 0) {
            pushed = true;
          }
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

  @Tag("world")
  @Test
  void eachSlalomPostStopsTheBumperAtTheMarkedRadius() {
    for (int i = 0; i < 3; i++) {
      String name = "Post" + "ABC".charAt(i);
      double x = 6.259 - 2 * i;
      double y = -.9785;
      try (var arena = practice()) {
        var spec = ChassisAssembly.nominal(DriveConfig.combatA());
        var body =
            arena.car("Robot", spec, new Pose(x, y + .8, Math.PI / 2), new Velocity(0, -3, 0));
        double impulse = 0;
        boolean separated = false;
        // 塑性碰撞后车可能贴桩停住。沿桩面法线驶离，核对接触真正结束。
        var reverse = Collections.nCopies(4, new Input(2, 0));
        while (arena.time() < .5) {
          if (arena.time() > .2) {
            body.drive(reverse);
          }
          for (var hit : arena.step()) {
            assertTrue(hit.involves(name) && hit.involves("Robot"), hit.toString());
            if (hit.phase() == Phase.BEGIN) {
              assertEquals(x, hit.point().x(), .01);
              assertEquals(y + .12, hit.point().y(), .01);
            }
            impulse += hit.normalImpulse();
            separated |= hit.phase() == Phase.END;
          }
        }
        assertTrue(impulse > 0, name);
        assertTrue(separated, name);
        assertTrue(body.state().pose().y() > y + .12 + spec.bumper().length() / 2, name);
      }
    }
  }

  private static MujocoWorld practice() {
    var arena = new MujocoWorld(PhysicsLoop.STEP);
    Practice.build(new ArenaLayout(Practice.LENGTH, Practice.WIDTH, arena), false);
    return arena;
  }
}
