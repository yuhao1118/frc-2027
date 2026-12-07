// Follower 停止验证：放 elevator 同包以访问 protected follower，用官方 VoltageOut(0) 覆盖 Follower 请求。
// 两台驱动 vs 仅 leader 驱动，断言位置有差异（闭环会补偿，不写"动力必然减半"）。DS/SimHooks/设备 finally 还原。
package frc.robot.subsystems.elevator;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.controls.VoltageOut;
import frc.robot.Constants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/** ElevatorIOSim follower 停止验证：同包访问 protected follower，官方 VoltageOut(0) 覆盖。 */
class ElevatorIOSimFollowerStopTest {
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

  // 两台驱动与仅 leader 驱动的最终位置应有差异（闭环会补偿，不断言动力减半）。
  // 200 周期 × 10ms = 2s，给 Phoenix sim 启动延迟后足够的驱动时间。
  @Test
  void followerStopChangesPosition() {
    double posBothMotors;
    var ioBoth = new ElevatorIOSim(ElevatorConfig.combatA());
    try {
      posBothMotors = runElevatorIOSim(ioBoth, 1.0, 200);
    } finally {
      ioBoth.close();
    }
    double posFollowerStopped;
    var ioStopped = new ElevatorIOSim(ElevatorConfig.combatA());
    try {
      // 同包访问 protected follower，用官方 VoltageOut(0) 覆盖 Follower 请求。
      ioStopped.follower.setControl(new VoltageOut(0).withEnableFOC(true));
      posFollowerStopped = runElevatorIOSim(ioStopped, 1.0, 200);
    } finally {
      ioStopped.close();
    }
    // 有意义的误差阈值：两台 vs 单台最终位置差应超过 5cm，证明 follower 确实贡献动力。
    assertTrue(
        Math.abs(posBothMotors - posFollowerStopped) > 0.05,
        "Two-motor vs follower-stopped positions should differ meaningfully: both="
            + posBothMotors
            + " stopped="
            + posFollowerStopped);
  }

  // 运行 ElevatorIOSim 指定周期数，返回最终位置。
  // 顺序：setControl → Timer.delay（推进真实 sim 时钟）→ updateInputs（读电压+物理积分）。
  private double runElevatorIOSim(ElevatorIOSim io, double targetMeters, int cycles) {
    var inputs = new ElevatorIO.ElevatorIOInputs();
    io.setPositionMeters(targetMeters); // 初始命令在首次 delay 前下发
    for (int i = 0; i < cycles; i++) {
      enableDriverStation(true);
      Timer.delay(Constants.LOOP_PERIOD_SECONDS);
      io.updateInputs(inputs);
    }
    return inputs.positionMeters;
  }

  private static void enableDriverStation(boolean enabled) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }
}
