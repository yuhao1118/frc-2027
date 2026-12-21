// 用同一个驾驶站动作比较同步和错峰。先等冷启动完成，再等电池从复位负载中恢复。
// 全推一秒，十字键上按 0.12 秒。两个工况均只操作 0 号手柄。
package frc.robot.power;

import frc.robot.auto.AutoScenarios;
import frc.robot.drive.ArenaScenario;
import frc.robot.robotstate.PoseState;
import frc.robot.sim.WorldOptions;
import frc.robot.sim.WorldOptions.Exercise;
import frc.robot.support.SimSession;
import sim.GamepadState;
import sim.GamepadState.Dpad;

public final class PowerScenario {
  private PowerScenario() {}

  public static void cycle(SimSession session, PoseState pose) {
    AutoScenarios.disable(session, pose);
    session.disable();
    ArenaScenario.start(session, pose);
    var pad = GamepadState.xbox();
    session.hold("手动重新加速", pad.leftStick(0, -.62), .65);
    session.hold("回中停车", pad, .9);
  }

  public static void lift(SimSession session, PoseState pose) {
    session.reportOnTimeout(
        "Superstructure/State", "Superstructure/RequestStatus", "Elevator/FaultReason");
    ArenaScenario.start(session, pose);
    session.waitFor(
        "电梯复位",
        () ->
            session.flag("Elevator/Initialized")
                && session.output("Superstructure/State").equals("IDLE"));
    var neutral = GamepadState.xbox();
    var drive = neutral.leftStick(0, -1);
    session.hold("静止等待回压", neutral, 1.5);
    if (WorldOptions.read(Exercise.POWER).loadTiming().equals("together")) {
      session.hold("同时加速和上升", drive.dpad(Dpad.UP), .12);
      session.hold("松开十字键并保持前进", drive, .88);
    } else {
      session.hold("先加速", drive, 1);
      session.hold("回中并上升", neutral.dpad(Dpad.UP), .12);
    }
    session.hold("松开摇杆和十字键", neutral, .35);
    session.waitFor(
        "等待上升结束", () -> !"RUNNING".equals(session.output("Superstructure/RequestStatus")));
    session.hold("观察停车和逐级恢复", neutral, 4.75);
  }
}
