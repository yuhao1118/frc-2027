// 检查断开的手柄即使保留了摇杆读数也不能证明已驾驶。
// 禁用后底盘仍有速度请求时，所有场景均应拒绝通过。
package frc.robot.drive;

import static frc.robot.support.SimLogSamples.*;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.support.SimLog;
import java.util.List;
import org.junit.jupiter.api.Test;

class DriveChecksTest {
  @Test
  void disconnectedStickCannotProveMotion() {
    var input = teleop();
    input.data().put("Driver/Connected", false);
    input.data().put("Driver/Forward", 0.4);
    var run = new SimLog(List.of(input), List.of(disabled()));
    var error = assertThrows(AssertionError.class, () -> DriveChecks.overrideAndDisconnect(run));
    assertTrue(error.getMessage().contains("手柄前推"), error::getMessage);
  }

  @Test
  void refusesContinuedDriveAfterDisable() {
    var end = disabled();
    end.data().put("RealOutputs/Drive/Request", "Velocity");
    var run = new SimLog(List.of(teleop()), List.of(end));
    assertThrows(AssertionError.class, () -> DriveChecks.stoppedAfterDisable(run));
  }
}
