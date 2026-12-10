// 验证空载 IN 不确认料件，blocked=true 后确认（真实 Phoenix 电流，不覆盖 inputs）。
// rollerJKgM2=0.0001 让空载电流在 0.15s 去抖窗口内回落；blocked 时 stall 电流 >20A 持续 0.15s 确认。
package frc.robot.subsystems.arm;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.Constants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.hardware.hal.SimBoolean;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimDeviceSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * ArmIOSim 空载/blocked 电流验证：真实 Phoenix 电流驱动 debouncer，不覆盖 inputs。
 *
 * <p>空载 IN：rollerJKgM2=0.0001（结构估算）使滚筒快速加速，stator 电流在 1778 的 0.15s coral 去抖窗口内回落到 20A 以下，debouncer
 * 不确认料件。 blocked=true：滚筒冻结，Phoenix stall 电流持续 >20A，0.15s 后 debouncer 确认 hasObject=true。
 */
class ArmIOSimNoLoadCurrentTest {
  static {
    assertTrue(HAL.initialize());
  }

  @BeforeEach
  void setUp() {
    SimHooks.resumeTiming();
    enableDriverStation(true);
  }

  @AfterEach
  void tearDown() {
    enableDriverStation(false);
    SimHooks.pauseTiming();
  }

  @Test
  void noLoadInDoesNotConfirmMaterialBlockedDoes() {
    var io = new ArmIOSim(ArmConfig.combatA());
    var arm = new Arm(io, ArmConfig.combatA(), Timer::getTimestamp, () -> true);
    try {
      arm.applyGoal(Arm.PivotState.UP, Math.PI, Arm.RollerState.IN);
      // 空载 IN：rollerJKgM2=0.0001 让电流在去抖窗口内回落，hasObject 保持 false。
      double noLoadCurrent = 0;
      for (int i = 0; i < 30; i++) {
        enableDriverStation(true);
        Timer.delay(Constants.LOOP_PERIOD_SECONDS);
        arm.readInputs();
        arm.applyGoal(Arm.PivotState.UP, Math.PI, Arm.RollerState.IN);
        noLoadCurrent = arm.rollerStatorCurrentAmps();
      }
      assertFalse(
          arm.hasObject(),
          "No-load IN should not confirm material within 0.3s, current=" + noLoadCurrent);
      // blocked=true：stall 电流 >20A 持续 0.15s → debouncer 确认 hasObject=true。
      SimBoolean blocked = new SimDeviceSim("sim:arm:rollerBlocked").getBoolean("blocked");
      assertNotNull(blocked, "rollerBlocked SimDevice should exist");
      blocked.set(true);
      double blockedCurrent = 0;
      for (int i = 0; i < 25; i++) {
        enableDriverStation(true);
        Timer.delay(Constants.LOOP_PERIOD_SECONDS);
        arm.readInputs();
        arm.applyGoal(Arm.PivotState.UP, Math.PI, Arm.RollerState.IN);
        blockedCurrent = arm.rollerStatorCurrentAmps();
      }
      assertTrue(
          arm.hasObject(),
          "Blocked IN should confirm material after 0.25s stall, current=" + blockedCurrent);
    } finally {
      arm.close();
    }
  }

  private static void enableDriverStation(boolean enabled) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }
}
