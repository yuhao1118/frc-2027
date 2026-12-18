// 模拟复位结束后电梯仍在原位的记录。
// 缺少方向键输入时，单独的到位标志不能当成上行成功。
package frc.robot.elevator;

import static frc.robot.support.SimLogSamples.*;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.util.List;
import org.junit.jupiter.api.Test;

class ElevatorChecksTest {
  @Test
  void atGoalAloneCannotPass() {
    var cold = teleop();
    var ready = teleop();
    for (Frame f : List.of(cold, ready)) {
      f.data().put("Driver/DpadUp", false);
      f.data().put("RealOutputs/Elevator/AtGoal", true);
      f.data().put("RealOutputs/Elevator/Position", 0.0);
      f.data().put("RealOutputs/Elevator/Initialized", f == ready);
    }
    var run = new SimLog(List.of(cold, ready), List.of(disabled()));
    var error = assertThrows(AssertionError.class, () -> ElevatorChecks.moveUpAndDown(run));
    assertTrue(error.getMessage().contains("DpadUp"), error::getMessage);
  }
}
