// 经原生栅格检查移动障碍物。不启动寻路命令，也不替换搜索器。
// 每个输入都是同一曝光下的场地车心，模拟调度之间重复读到同一帧。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.NavigationFixture;
import frc.robot.robotstate.ObstacleState.Snapshot;
import java.io.IOException;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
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
    obstacles.accept(Snapshot.EMPTY);
    bridge.updateDynamicObstacles();
    assertTrue(grid.isCellFree(reversed));
    assertTrue(grid.isCellFree(Translation2d.ZERO));
  }

  @Test
  void predictsFromExposureAndDropsAmbiguousHistory(@TempDir Path directory) throws IOException {
    startUtility(new Sensors());
    useGrid(NavigationFixture.open(directory));
    observe(1, -.60);
    observe(1.06, -.30);
    observe(1.12, 0);
    assertEquals(.50, obstacles.getPredictedDisplacement().getY(), 1e-9);

    obstacles.accept(new Snapshot(1.18, List.of(Translation2d.ZERO, new Translation2d(0, .3))));
    assertEquals(Translation2d.ZERO, obstacles.getPredictedDisplacement());
    observe(1.24, .6);
    observe(1.30, .9);
    assertEquals(Translation2d.ZERO, obstacles.getPredictedDisplacement());
    observe(1.36, 2);
    assertEquals(Translation2d.ZERO, obstacles.getPredictedDisplacement());
  }

  private void observe(double capture, double y) {
    obstacles.accept(new Snapshot(capture, List.of(new Translation2d(0, y))));
    bridge.updateDynamicObstacles();
  }
}
