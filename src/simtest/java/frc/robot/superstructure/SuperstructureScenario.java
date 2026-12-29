// 只通过驾驶站发按键和摇杆。按已记录的反馈推进，不向机器人提交命令。
// 条件缺失时由会话给出当前的动作、故障和等待原因。
package frc.robot.superstructure;

import frc.robot.robotstate.PoseState;
import frc.robot.support.SimSession;
import org.wpilib.simulation.SimDeviceSim;
import sim.GamepadState;
import sim.GamepadState.Button;
import sim.SimDriver.Mode;
import sim.SimDriver.Station;

public final class SuperstructureScenario {
  private SuperstructureScenario() {}

  public static void load(SimSession session, PoseState pose) {
    begin(session, Station.BLUE);
    collect(session);
    session.hold("电梯上升同时加速", GamepadState.xbox().triggers(1, 0).leftStick(0, -.5), .28);
    prepare(session);
    session.hold("高位直行", GamepadState.xbox().triggers(1, 0).leftStick(0, -.65), .52);
    session.hold("保留上装目标急刹", GamepadState.xbox().triggers(1, 0), .72);
    session.hold("松开请求", GamepadState.xbox(), .14);
    waitReady(session, "CORAL_IDLE");
  }

  private static void begin(SimSession session, Station station) {
    session.reportOnTimeout(
        "Superstructure/State",
        "Superstructure/Ready",
        "Superstructure/FaultReason",
        "Superstructure/Reef/WaitingReason",
        "Elevator/Position",
        "Simulation/Mechanisms/ArmRad",
        "Simulation/Mechanisms/IntakeRad");
    session.checkWhileEnabled(
        () -> {
          if (session.output("Superstructure/State").equals("FAULT_LATCHED")) {
            throw new IllegalStateException("机构故障 " + session.output("Superstructure/FaultReason"));
          }
        });
    session.select(station, Mode.TELEOP, "Teleop");
    session.enable();
    waitReady(session, "CORAL_IDLE");
  }

  private static void collect(SimSession session) {
    session.hold("RT 地面取料", GamepadState.xbox().triggers(0, 1), .10);
    waitFor(session, "CORAL_PRE_HANDOFF");
    session.hold("已检测，松 RT", GamepadState.xbox(), .08);
    waitFor(session, "CORAL_HANDOFF");
    session.waitFor("持料确认", () -> session.output("Superstructure/HeldPiece").equals("CORAL_ARM"));
    waitReady(session, "CORAL_IDLE");
  }

  private static void prepare(SimSession session) {
    session.hold("LT 准备 L4", GamepadState.xbox().triggers(1, 0), .10);
    waitReady(session, "CORAL_PREPARE_SCORE");
  }

  private static void waitFor(SimSession session, String state) {
    session.waitFor(state, () -> session.output("Superstructure/State").equals(state));
  }

  private static void waitReady(SimSession session, String state) {
    session.waitFor(
        state + " 到位",
        () ->
            session.output("Superstructure/State").equals(state)
                && session.flag("Superstructure/Ready"));
  }

  public static void handoff(SimSession session, PoseState pose) {
    begin(session, Station.BLUE);
    session.hold("短按 RT，提前取消", GamepadState.xbox().triggers(0, 1), .22);
    session.hold("B 收回", GamepadState.xbox().press(Button.FACE_RIGHT), .08);
    release(session, "CORAL_IDLE");
    collect(session);
    score(session);

    session.hold("X 切换 Algae", GamepadState.xbox().press(Button.FACE_LEFT), .09);
    release(session, "ALGAE_IDLE");
    session.hold("Y 取高位 Algae", GamepadState.xbox().press(Button.FACE_UP), .09);
    waitFor(session, "ALGAE_POST_GET");
    release(session, "ALGAE_REST");
    session.hold("LT 准备 Barge", GamepadState.xbox().triggers(1, 0), .08);
    waitReady(session, "ALGAE_PRE_BARGE");
    fire(session, "ALGAE_SCORE_BARGE");
    release(session, "ALGAE_IDLE");
    session.hold("X 切回 Coral", GamepadState.xbox().press(Button.FACE_LEFT), .09);
    release(session, "CORAL_IDLE");
    session.hold("A 上臂取料", GamepadState.xbox().press(Button.FACE_DOWN), .1);
    session.waitFor("再次持料", () -> session.output("Superstructure/HeldPiece").equals("CORAL_ARM"));
    release(session, "CORAL_IDLE");
    session.disable();
    begin(session, Station.RED);
    score(session);

    // 此处只操作物料开关，保持光束通畅，确认不会因 RT 持续按下而自动生成物料。
    session.waitFor(
        "手动模式，停用自动物料",
        () -> {
          new SimDeviceSim("sim:material").getBoolean("automatic").set(false);
          return true;
        });
    session.hold("RT 等待人工挡光", GamepadState.xbox().triggers(0, 1), .95);
    session.hold("RT 松开", GamepadState.xbox(), .09);
    waitReady(session, "CORAL_IDLE");
    session.hold("取料时拔掉手柄", GamepadState.xbox().triggers(0, 1), .16);
    session.waitFor(
        "检查断连保护",
        () -> {
          session.checkWhileEnabled(() -> {});
          return true;
        });
    session.hold("手柄断开", GamepadState.UNPLUGGED, .26);
  }

  private static void score(SimSession session) {
    prepare(session);
    fire(session, "CORAL_AFTER_SCORE");
    release(session, "CORAL_IDLE");
  }

  private static void fire(SimSession session, String state) {
    session.hold("RB 出料", GamepadState.xbox().triggers(1, 0).press(Button.RIGHT_BUMPER), .08);
    waitFor(session, state);
    session.waitFor("清料完成", () -> session.output("Superstructure/HeldPiece").equals("NONE"));
  }

  private static void release(SimSession session, String state) {
    session.hold("松开请求", GamepadState.xbox(), .09);
    waitReady(session, state);
  }
}
