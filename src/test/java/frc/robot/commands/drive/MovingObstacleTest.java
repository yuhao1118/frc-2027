// 经原生栅格检查移动障碍物。不启动寻路命令，也不替换搜索器。
// 每个输入都是同一曝光下的场地车心，模拟调度之间重复读到同一帧。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.NavigationFixture;
import frc.robot.lib.vision.ObjectObservation;
import java.io.IOException;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.Translation2d;

class MovingObstacleTest extends DriveUtilityFixture {
  @Test
  void extendsOnlyTheLeadingEdgeAndClearsWithTheObservation(@TempDir Path directory)
      throws IOException {
    startUtility(new Sensors());
    var grid = NavigationFixture.open(directory);
    useGrid(grid);
    var ahead = new Translation2d(0, -2.0);
    var reversed = new Translation2d(0, 2.6);

    observe(1, .60);
    observe(1.06, .30);
    observe(1.06, .30);
    assertTrue(grid.isCellFree(ahead));

    observe(1.12, 0);
    observe(1.12, 0);
    assertFalse(grid.isCellFree(ahead));
    assertTrue(grid.isCellFree(new Translation2d(0, 2.0)));
    assertFalse(grid.isCellFree(new Translation2d(0, 1.6)));

    observe(1.18, .30);
    assertTrue(grid.isCellFree(ahead));
    assertTrue(grid.isCellFree(reversed));

    observe(1.24, .60);
    assertFalse(grid.isCellFree(reversed));
    obstacles.acceptObservation(ObjectObservation.EMPTY);
    bridge.updateDynamicObstacles();
    assertTrue(grid.isCellFree(reversed));
    assertTrue(grid.isCellFree(Translation2d.ZERO));
  }

  @ParameterizedTest
  @ValueSource(ints = {30, 60})
  void predictsAtCameraRateAndFallsBackToEachMeasuredBox(int fps, @TempDir Path directory)
      throws IOException {
    startUtility(new Sensors());
    var grid = NavigationFixture.open(directory);
    useGrid(grid);

    // 车辆以 5 m/s 匀速行驶，第七帧到达原点。每个三帧窗口都应估出相同速度。
    for (int frame = 0; frame <= 6; frame++) {
      double remaining = (6.0 - frame) / fps;
      observe(1.12 - remaining, -5 * remaining);
      if (frame >= 2) {
        assertEquals(5, obstacles.getFieldVelocity().getY(), 1e-9);
      }
    }
    var ahead = new Translation2d(0, 2);
    assertFalse(grid.isCellFree(ahead));

    var other = new Translation2d(4, 0);
    obstacles.acceptObservation(new ObjectObservation(1.18, List.of(Translation2d.ZERO, other)));
    bridge.updateDynamicObstacles();
    assertFalse(grid.isCellFree(Translation2d.ZERO));
    assertFalse(grid.isCellFree(other));
    assertTrue(grid.isCellFree(ahead));
    assertTrue(grid.isCellFree(other.plus(ahead)));

    observe(1.24, .6);
    observe(1.30, .9);
    assertEquals(Translation2d.ZERO, obstacles.getFieldVelocity());
    observe(1.36, 1.2);
    assertEquals(5, obstacles.getFieldVelocity().getY(), 1e-9);
    observe(1.42, 2);
    assertEquals(Translation2d.ZERO, obstacles.getFieldVelocity());

    // 相邻位移都在 5 cm 误差内，但 2 ms 内走 4 cm 会推算出 20 m/s。
    observe(1.421, 2.02);
    observe(1.422, 2.04);
    assertEquals(Translation2d.ZERO, obstacles.getFieldVelocity());
  }

  private void observe(double capture, double y) {
    obstacles.acceptObservation(new ObjectObservation(capture, List.of(new Translation2d(0, y))));
    bridge.updateDynamicObstacles();
  }
}
