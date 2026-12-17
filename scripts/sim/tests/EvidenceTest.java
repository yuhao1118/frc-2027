// 构造短日志区间，验证不能把缺失证据、旧成功或一拍到位判成通过。
// 事件可以同拍出现多条，解析时按命令和事件字段匹配。
package acceptance;

import static org.junit.jupiter.api.Assertions.*;

import acceptance.SimLog.Frame;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;

class EvidenceTest {
  private static Frame sample(boolean enabled) {
    var data = new LogTable(0);
    data.put("DriverStation/Enabled", enabled);
    data.put("DriverStation/DSAttached", enabled);
    data.put("DriverStation/AllianceStation", 4L);
    data.put("DriverStation/RobotMode", "AUTONOMOUS");
    data.put("DriverStation/OpMode", "arc");
    data.put("RealOutputs/Drive/Request", "Idle");
    data.put("RealOutputs/Auto/Name", "arc");
    data.put("RealOutputs/Auto/Result", "SUCCESS");
    data.put("RealOutputs/Scheduler/Events", new String[0]);
    return new Frame(data);
  }

  @Test
  void refusesMissingEvidence() {
    assertThrows(
        AssertionError.class, () -> new Frame(new LogTable(0)).flag("DriverStation/Enabled"));
    assertThrows(AssertionError.class, () -> SimLog.split(List.of(sample(false), sample(false))));
    assertThrows(AssertionError.class, () -> SimLog.split(List.of(sample(false), sample(true))));
  }

  @Test
  void rejectsWrongSourceAndReplay() {
    Frame sample = sample(false);
    sample.data().put("RealMetadata/RobotMode", "COMBAT_A");
    assertThrows(AssertionError.class, () -> SimLog.checkSource(sample));
    sample.data().put("RealMetadata/RobotMode", "SIM");
    sample.data().put("ReplayMetadata/RobotMode", "REPLAY");
    assertThrows(AssertionError.class, () -> SimLog.checkSource(sample));
  }

  @Test
  void previewSuccessCannotPassAndRestartIsSeparate() {
    var runs =
        SimLog.split(
            List.of(sample(false), sample(true), sample(false), sample(true), sample(false)));
    assertEquals(2, runs.size());
    assertThrows(AssertionError.class, () -> AutoChecks.finish(runs.getLast(), "arc"));
  }

  @Test
  void sameFrameRejectionReportsActualFailure() {
    var start = sample(true);
    start
        .data()
        .put(
            "RealOutputs/Scheduler/Events",
            new String[] {
              "{\"command\":\"Other\",\"event\":\"INITIALIZE\"}",
              "{\"event\":\"INITIALIZE\",\"command\":\"FollowTrajectory\"}"
            });
    start.data().put("RealOutputs/Auto/Result", "FAULT");
    start.data().put("RealOutputs/Auto/Reason", "POSE_UNHEALTHY");
    var run = SimLog.split(List.of(sample(false), start, sample(false))).getFirst();
    var error = assertThrows(AssertionError.class, () -> AutoChecks.finish(run, "arc"));
    assertTrue(error.getMessage().contains("POSE_UNHEALTHY"), error::getMessage);
  }

  @Test
  void disconnectedStickCannotProveMotion() {
    var input = sample(true);
    input.data().put("DriverStation/OpMode", "Teleop");
    input.data().put("DriverStation/RobotMode", "TELEOPERATED");
    input.data().put("Driver/Connected", false);
    input.data().put("Driver/Forward", 0.4);
    var run = SimLog.split(List.of(sample(false), input, sample(false))).getFirst();
    var error = assertThrows(AssertionError.class, () -> TeleopChecks.drive(run));
    assertTrue(error.getMessage().contains("手柄前推"), error::getMessage);
  }

  @Test
  void atGoalAloneCannotPass() {
    var cold = sample(true);
    var ready = sample(true);
    for (Frame f : List.of(cold, ready)) {
      f.data().put("DriverStation/OpMode", "Teleop");
      f.data().put("DriverStation/RobotMode", "TELEOPERATED");
      f.data().put("Driver/DpadUp", false);
      f.data().put("RealOutputs/Elevator/AtGoal", true);
      f.data().put("RealOutputs/Elevator/Position", 0.0);
      f.data().put("RealOutputs/Elevator/Initialized", f == ready);
    }
    var run = SimLog.split(List.of(sample(false), cold, ready, sample(false))).getFirst();
    var error = assertThrows(AssertionError.class, () -> TeleopChecks.elevator(run));
    assertTrue(error.getMessage().contains("DpadUp"), error::getMessage);
  }
}
