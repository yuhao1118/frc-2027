// 验证对手的开局占地和训练区选点。实际驾驶、退让及供电由整车源日志复核。
// 对抗只在自由驾驶与指定验收出现，计分课程和原厂底盘保持无对手。
package frc.robot.sim;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.sim.WorldOptions.Exercise;
import frc.robot.sim.WorldOptions.Opponent;
import java.util.List;
import java.util.Properties;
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
    assertTrue(north.getY() > 6 && north.getX() < 10.5);
    assertTrue(east.getY() > 6 && east.getX() > 14.5);
    assertEquals(destination, zone.steer(east, destination));
    var between = new Translation2d(11.24, 4.08);
    assertEquals(4, zone.steer(between, destination).getY());
    assertTrue(zone.steer(between, destination).getX() > 12);
    assertTrue(zone.steer(between, zone.home()).getX() < 11);
  }
}
