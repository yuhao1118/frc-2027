// 只读本次整车原始日志，核对真实关节、设备反馈和动作顺序。
// 真值用于对照，绝不作为控制完成的来源。
package frc.robot.superstructure;

import static frc.robot.support.SimLog.find;
import static org.junit.jupiter.api.Assertions.*;

import frc.robot.drive.DriveChecks;
import frc.robot.robotstate.RobotComponentState;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import frc.robot.vision.VisionChecks;
import java.util.List;
import org.wpilib.math.geometry.Pose3d;

public final class SuperstructureChecks {
  private static final String MODEL = "RealOutputs/Simulation/Mechanisms/";

  private SuperstructureChecks() {}

  public static void load(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var frames = run.active();
    int home = find(frames, 0, "回零完成", f -> f.flag("Elevator/Inputs/Initialized"));
    assertTrue(home > 0);
    var zero = frames.get(home);
    assertEquals(0, zero.number(MODEL + "CarriageMeters"), .02);
    int ground = state(frames, home, "CORAL_GROUND_INTAKE");
    int transfer = state(frames, ground, "CORAL_HANDOFF");
    int arm =
        find(
            frames,
            transfer,
            "上臂持料",
            f -> f.output("Superstructure/HeldPiece").equals("CORAL_ARM"));
    int high =
        find(
            frames,
            arm,
            "L4 到位",
            f ->
                f.output("Superstructure/State").equals("CORAL_PREPARE_SCORE")
                    && f.flag("RealOutputs/Superstructure/Ready"));
    int overlap =
        find(
            frames,
            arm,
            "电梯上升同时加速",
            f ->
                f.modelSpeed() > .25
                    && f.number("Elevator/Inputs/VelocityMps") > .20
                    && f.output("Superstructure/PowerIntent").equals("ELEVATOR_UP"));
    assertTrue(overlap < high);
    var top = frames.get(high);
    assertEquals(1.381125, top.number(MODEL + "CarriageMeters"), .03);
    assertTrue(top.flag("RealOutputs/RobotState/Pose/Precise"));
    int moving = find(frames, high, "高位加速", f -> f.modelSpeed() > 1);
    int stopped = find(frames, moving, "高位刹停", f -> f.modelSpeed() < .15);
    DriveChecks.load(frames, home, high, stopped);
    VisionChecks.braking(frames, high, stopped);
    noInterference(frames);
    for (var f : frames) {
      assertEquals(2 * f.number(MODEL + "StageMeters"), f.number(MODEL + "CarriageMeters"), .005);
      components(f);
      assertEquals("NONE", f.output("Superstructure/FaultReason"));
    }
  }

  private static int state(List<Frame> frames, int from, String state) {
    return find(frames, from, state, f -> state.equals(f.output("Superstructure/State")));
  }

  public static void blue(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop");
    var frames = run.active();
    int cancel = state(frames, state(frames, 0, "CORAL_GROUND_INTAKE"), "CANCEL");
    int ground = state(frames, cancel, "CORAL_GROUND_INTAKE");
    assertTrue(
        frames.subList(0, ground).stream()
            .allMatch(f -> f.output("Superstructure/HeldPiece").equals("NONE")));
    int transfer = state(frames, ground, "CORAL_HANDOFF");
    int scored = verifyScore(frames, transfer, "LEFT");
    int pickup = state(frames, scored, "ALGAE_GET");
    int rest = state(frames, pickup, "ALGAE_REST");
    assertEquals("ALGAE_ARM", frames.get(rest).output("Superstructure/HeldPiece"));
    int barge = state(frames, rest, "ALGAE_SCORE_BARGE");
    int empty = state(frames, barge, "ALGAE_IDLE");
    assertEquals("NONE", frames.get(empty).output("Superstructure/HeldPiece"));
    state(frames, empty, "CORAL_ARM_SOURCE");
    assertEquals("CORAL_ARM", frames.getLast().output("Superstructure/HeldPiece"));

    for (var f : frames) {
      assertEquals("NONE", f.output("Superstructure/FaultReason"));
    }

    noInterference(frames);
  }

  public static void red(SimLog run) {
    run.checkMode("TELEOPERATED", "Teleop", 1);
    var frames = run.active();
    assertEquals("CORAL_ARM", frames.getFirst().output("Superstructure/HeldPiece"));
    int scored = verifyScore(frames, 0, "RIGHT");
    int manual = state(frames, scored, "CORAL_GROUND_INTAKE");
    int release = state(frames, manual, "CORAL_IDLE");
    assertTrue(frames.get(release).time() - frames.get(manual).time() > .85);
    int fault = state(frames, release, "FAULT_LATCHED");

    for (var f : frames.subList(manual, frames.size())) {
      assertEquals("NONE", f.output("Superstructure/HeldPiece"));
    }

    for (var f : frames.subList(fault, frames.size())) {
      assertEquals("DRIVER_DISCONNECTED", f.output("Superstructure/FaultReason"));
      assertEquals("OFF", f.output("Arm/RollerRequested"));
      assertEquals("OFF", f.output("Intake/RollerRequested"));
    }
    noInterference(frames);
  }

  private static int verifyScore(List<Frame> frames, int from, String side) {
    int prepare = state(frames, from, "CORAL_PREPARE_SCORE");
    int start = state(frames, prepare, "CORAL_START_SCORE");
    int place = state(frames, start, "CORAL_PLACE_SCORE");
    int after = state(frames, place, "CORAL_AFTER_SCORE");
    assertEquals("CORAL_ARM", frames.get(prepare).output("Superstructure/HeldPiece"));
    for (var f : frames.subList(start, after + 1)) {
      assertTrue(f.flag("RealOutputs/RobotState/Pose/Precise"));
      assertEquals(side, f.output("Superstructure/Reef/LockedReefSide"));
      assertEquals("None", f.output("Superstructure/Reef/WaitingReason"));
    }
    return find(frames, after, "清料确认", f -> f.output("Superstructure/HeldPiece").equals("NONE"));
  }

  private static void noInterference(List<Frame> frames) {
    for (var f : frames) {
      assertEquals(
          0,
          f.strings(MODEL + "ContactPairs").length,
          () ->
              "机构干涉 "
                  + f.time()
                  + " "
                  + f.output("Superstructure/State")
                  + " "
                  + String.join(",", f.strings(MODEL + "ContactPairs")));
    }
  }

  private static void components(Frame f) {
    var rollers = f.numbers(MODEL + "RollerRad");
    var truth =
        RobotComponentState.computeComponents(
            f.number(MODEL + "StageMeters"),
            f.number(MODEL + "CarriageMeters"),
            f.number(MODEL + "ArmRad"),
            rollers[0],
            f.number(MODEL + "IntakeRad"),
            rollers[1],
            rollers[2]);
    assertArrayEquals(truth, f.data().get(MODEL + "Components", Pose3d.struct, new Pose3d[0]));
    var feedback =
        f.data().get("RealOutputs/RobotState/RobotComponents", Pose3d.struct, new Pose3d[0]);
    if (!f.flag("Elevator/Inputs/Initialized") || !f.flag("Arm/Inputs/Initialized")) {
      assertEquals(0, feedback.length);
      assertFalse(f.flag("RealOutputs/RobotState/ComponentsAvailable"));
      return;
    }
    assertTrue(f.flag("RealOutputs/RobotState/ComponentsAvailable"));
    double h = f.number("Elevator/Inputs/PositionMeters");
    assertArrayEquals(
        RobotComponentState.computeComponents(
            h / 2,
            h,
            f.number("Arm/Inputs/PositionRad"),
            f.number("Arm/Inputs/RollerAngleRad"),
            f.number("Intake/Inputs/PositionRad"),
            f.number("Intake/Inputs/RollerAngleRad"),
            f.number("Intake/Inputs/CenteringAngleRad")),
        feedback);
  }
}
