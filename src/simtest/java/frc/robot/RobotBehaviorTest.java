// 单独的 JUnit 进程读取本次整车日志，逐段核对启动后的行为和停止结果。
// 原始日志和输入会话都要完整，正常的 JVM 退出码无法单独证明动作成功。
package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.drive.ArenaChecks;
import frc.robot.drive.DriveChecks;
import frc.robot.power.BatteryChecks;
import frc.robot.sim.WorldOptions;
import frc.robot.support.SimLog;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;

final class RobotBehaviorTest {
  @Test
  void verifyCurrentRun() throws IOException {
    var path = Path.of(System.getProperty("evidence"));
    var scenario = SimScenario.named(System.getProperty("scenario"));
    var options = WorldOptions.read(scenario.exercise());
    var outcome = Files.readString(path.resolve("session.txt")).strip();
    System.out.println("输入会话 " + outcome);
    var runs = SimLog.read(path.resolve("source.wpilog"));
    var checks = scenario.checks(options);
    assertEquals(checks.size(), runs.size(), "启动次数不符，输入会话 " + outcome);
    // 先核对时间与供电证据。不要把缺测造成的偏差计成某一组的控制失败。
    if (!options.world().equals("phoenix")) {
      for (var run : runs) ArenaChecks.valid(run, options);
      BatteryChecks.verify(runs, options);
    }
    for (int i = 0; i < runs.size(); i++) {
      var run = runs.get(i);
      checkModeTiming(run);
      checks.get(i).accept(run);
      DriveChecks.stoppedAfterDisable(run);
    }
    assertEquals("完成", outcome);
  }

  // 每个模式都启动同一张根图。驾驶站状态与实际调度必须在同一帧变化。
  private static void checkModeTiming(SimLog run) {
    var start = run.active().getFirst();
    var stop = run.after().getFirst();
    assertTrue(start.event("SuperstructureRoot", "INITIALIZE"), start.time() + " s 启动时缺少根命令");
    assertTrue(stop.event("SuperstructureRoot", "INTERRUPT"), stop.time() + " s 停止时根命令未取消");
  }
}
