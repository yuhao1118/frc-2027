// 单独的 JUnit 进程读取当前场景，必须同时核实运行完整性与行为。
// 保留异常场景的原始输出，不让正常的 JVM 退出码代替场景结论。
package acceptance;

import static org.junit.jupiter.api.Assertions.*;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;

final class BehaviorTest {
  @Test
  void verifyCurrentRun() throws IOException {
    var path = Path.of(System.getProperty("evidence"));
    var scenario = System.getProperty("scenario");
    var outcome = Files.readString(path.resolve("session.txt")).strip();
    System.out.println("输入会话 " + outcome);
    var runs = SimLog.read(path.resolve("source.wpilog"));
    int expected = 1;
    if (scenario.equals("restart")) expected = 2;
    assertEquals(expected, runs.size(), outcome);
    var first = runs.getFirst();
    switch (scenario) {
      case "elevator" -> TeleopChecks.elevator(first);
      case "teleop" -> TeleopChecks.drive(first);
      case "straight", "arc" -> AutoChecks.finish(first, scenario);
      case "disable" -> AutoChecks.cancel(first, "straight");
      case "restart" -> {
        AutoChecks.cancel(first, "arc");
        AutoChecks.finish(runs.getLast(), "arc");
      }
      default -> fail("未知场景 " + scenario);
    }
    assertEquals("完成", outcome);
  }
}
