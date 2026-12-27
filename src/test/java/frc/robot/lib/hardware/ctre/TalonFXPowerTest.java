// 检查采样时刻、设频和状态码的独立失效边界。
// 回馈保留原符号，由电源摘要决定如何计入。
package frc.robot.lib.hardware.ctre;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.StatusCode;
import frc.robot.lib.hardware.ctre.TalonFXPower.Inputs;
import frc.robot.subsystems.drive.DriveIOInputsAutoLogged;
import frc.robot.subsystems.elevator.ElevatorIOInputsAutoLogged;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;

class TalonFXPowerTest {
  @Test
  void replayOnlyReportsFinalBaselineReadFailures() {
    var log = new LogTable(0);
    var recorded = new ElevatorIOInputsAutoLogged();
    var restored = new ElevatorIOInputsAutoLogged();
    var motors = List.of("LEADER", "FOLLOWER");

    restored.fromLog(log);
    assertTrue(restored.limitReadIssues("ELEVATOR", motors).isEmpty());

    recorded.limitStatus[0] = "BASELINE";
    recorded.limitStatus[1] = "RxTimeout";
    recorded.toLog(log);
    restored.fromLog(log);

    assertTrue(restored.limitReadIssues("ELEVATOR", motors).isEmpty());

    recorded.limitStatus[0] = "DISCONNECTED";
    recorded.limitStatus[1] = "BASELINE_RxTimeout";
    recorded.toLog(log);
    restored.fromLog(log);

    assertEquals(
        List.of("ELEVATOR_LIMIT_READ_FAILED/FOLLOWER/RxTimeout"),
        restored.limitReadIssues("ELEVATOR", motors));
  }

  @Test
  void existingLogKeysAndIndependentCopiesWorkForBothMechanisms() {
    var table = new LogTable(0);
    var drive = new DriveIOInputsAutoLogged();
    var elevator = new ElevatorIOInputsAutoLogged();
    var driveLog = table.getSubtable("Drive/State");
    var elevatorLog = table.getSubtable("Elevator/Inputs");

    drive.fromLog(driveLog);
    elevator.fromLog(elevatorLog);

    assertEquals(8, drive.supplyValid.length);
    assertEquals(2, elevator.supplyValid.length);
    assertFalse(drive.supplyValid[7]);
    assertEquals("MISSING", elevator.supplyStatus[1]);
    assertTrue(Double.isNaN(elevator.limitConfirmedAmps[0]));

    fill(drive, 10);
    fill(elevator, 100);
    drive.toLog(driveLog);
    elevator.toLog(elevatorLog);

    assertArrayEquals(drive.supplyCurrentAmps, driveLog.get("SupplyCurrentAmps", new double[0]));
    assertArrayEquals(elevator.limitStatus, elevatorLog.get("LimitStatus", new String[0]));

    checkCopy(drive, drive.clone());
    checkCopy(elevator, elevator.clone());
    var restoredDrive = new DriveIOInputsAutoLogged();
    var restoredElevator = new ElevatorIOInputsAutoLogged();

    restoredDrive.fromLog(driveLog);
    restoredElevator.fromLog(elevatorLog);
    checkCopy(drive, restoredDrive);
    checkCopy(elevator, restoredElevator);
  }

  private static void fill(Inputs in, int offset) {
    for (int i = 0; i < in.supplyValid.length; i++) {
      in.supplyCurrentAmps[i] = offset + i;
      in.supplyAgeSeconds[i] = i * .01;
      in.supplyValid[i] = i % 2 == 0;
      in.supplyStatus[i] = "sample-" + i;
      in.limitTargetAmps[i] = offset + i + 1;
      in.limitConfirmedAmps[i] = offset + i + 2;
      in.limitGeneration[i] = offset + i + 3;
      in.limitDurationMs[i] = i + .5;
      in.limitStatus[i] = "limit-" + i;
    }
  }

  private static void checkCopy(Inputs source, Inputs copy) {
    assertArrayEquals(source.supplyCurrentAmps, copy.supplyCurrentAmps);
    assertArrayEquals(source.supplyAgeSeconds, copy.supplyAgeSeconds);
    assertArrayEquals(source.supplyValid, copy.supplyValid);
    assertArrayEquals(source.supplyStatus, copy.supplyStatus);
    assertArrayEquals(source.limitTargetAmps, copy.limitTargetAmps);
    assertArrayEquals(source.limitConfirmedAmps, copy.limitConfirmedAmps);
    assertArrayEquals(source.limitGeneration, copy.limitGeneration);
    assertArrayEquals(source.limitDurationMs, copy.limitDurationMs);
    assertArrayEquals(source.limitStatus, copy.limitStatus);
    assertNotSame(source.supplyCurrentAmps, copy.supplyCurrentAmps);
    assertNotSame(source.limitStatus, copy.limitStatus);
  }

  @Test
  void rejectsStaleNonfiniteOrUnhealthySupply() {
    var ok = StatusCode.OK;
    var error = StatusCode.RxTimeout;

    assertEquals("OK", TalonFXPower.validate(true, ok, 50, ok, true, .1, -5));
    assertEquals("STALE", TalonFXPower.validate(true, ok, 50, ok, true, .101, 1));
    assertEquals("STALE", TalonFXPower.validate(true, ok, 50, ok, false, 0, 1));
    assertEquals("STALE", TalonFXPower.validate(true, ok, 50, ok, true, Double.NaN, 1));
    assertEquals("DISCONNECTED", TalonFXPower.validate(false, ok, 50, ok, true, 0, 1));
    assertEquals("LOW_FREQUENCY", TalonFXPower.validate(true, ok, 10, ok, true, 0, 1));
    assertEquals("INVALID_CURRENT", TalonFXPower.validate(true, ok, 50, ok, true, 0, Double.NaN));
    assertEquals("RxTimeout", TalonFXPower.validate(true, error, 50, ok, true, 0, 1));
    assertEquals("RxTimeout", TalonFXPower.validate(true, ok, 50, error, true, 0, 1));
  }
}
