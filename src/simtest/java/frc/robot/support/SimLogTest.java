// 验证来源和使能区间，拒绝缺失证据及回放输出。
// 两次使能必须分段，即使上一次运行留下成功记录。
package frc.robot.support;

import static frc.robot.support.SimLogSamples.*;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.support.SimLog.Frame;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;

class SimLogTest {
  @Test
  void refusesMissingEvidence() {
    assertThrows(
        AssertionError.class, () -> new Frame(new LogTable(0)).flag("DriverStation/Enabled"));
    assertThrows(AssertionError.class, () -> SimLog.split(List.of(disabled(), disabled())));
    assertThrows(AssertionError.class, () -> SimLog.split(List.of(disabled(), teleop())));
  }

  @Test
  void rejectsWrongSourceAndReplay() {
    Frame sample = disabled();
    sample.data().put("RealMetadata/RobotMode", "COMBAT_A");
    assertThrows(AssertionError.class, () -> SimLog.checkSource(sample));
    sample.data().put("RealMetadata/RobotMode", "SIM");
    sample.data().put("ReplayMetadata/RobotMode", "REPLAY");
    assertThrows(AssertionError.class, () -> SimLog.checkSource(sample));
  }

  @Test
  void splitsRestartAtTheDisableEdge() {
    var runs = SimLog.split(List.of(disabled(), teleop(), disabled(), teleop(), disabled()));
    assertEquals(2, runs.size());
  }
}
