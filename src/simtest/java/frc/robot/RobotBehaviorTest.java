// 单独的 JUnit 进程读取本次整车日志，逐段核对使能后的行为和禁用停车。
// 原始日志和输入会话都要完整，正常的 JVM 退出码无法单独证明动作成功。
package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.drive.DriveChecks;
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
    var outcome = Files.readString(path.resolve("session.txt")).strip();
    System.out.println("输入会话 " + outcome);
    var runs = SimLog.read(path.resolve("source.wpilog"));
    assertEquals(scenario.checks().size(), runs.size(), "使能次数不符，输入会话 " + outcome);
    for (int i = 0; i < runs.size(); i++) {
      var run = runs.get(i);
      scenario.checks().get(i).accept(run);
      DriveChecks.stoppedAfterDisable(run);
    }
    assertEquals("完成", outcome);
  }
}
