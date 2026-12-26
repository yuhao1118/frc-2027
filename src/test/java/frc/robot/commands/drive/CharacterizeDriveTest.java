// 分轴、分方向逐项检查八种电压激励。每次单独调度，不串联。
// 检查停止拍的 IO 写入次数，不能在退出时才覆盖故障拍已下发的电压。
package frc.robot.commands.drive;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.commands.drive.CharacterizeDrive.Options;
import frc.robot.commands.drive.CharacterizeDrive.Options.Axis;
import frc.robot.commands.drive.CharacterizeDrive.Options.Direction;
import frc.robot.commands.drive.CharacterizeDrive.Options.Mode;
import java.util.stream.Stream;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import org.wpilib.system.Timer;

class CharacterizeDriveTest extends DriveUtilityFixture {
  private int voltWrites;
  private boolean steer;
  private double volts;
  private final Sensors sensors =
      new Sensors() {
        @Override
        public void characterize(double requestedVolts, boolean steerAxis) {
          volts = requestedVolts;
          steer = steerAxis;
          voltWrites++;
          odometry.stopped = false;
        }

        @Override
        public void stop() {
          volts = 0;
          super.stop();
        }
      };

  @BeforeEach
  void setUp() {
    startUtility(sensors);
  }

  private static Stream<Options> options() {
    var cases = Stream.<Options>builder();
    for (var mode : Mode.values())
      for (var axis : Axis.values())
        for (var direction : Direction.values()) cases.add(new Options(mode, axis, direction));
    return cases.build();
  }

  private CharacterizeDrive start(Options options) {
    var command = new CharacterizeDrive(drive, pose, Timer::getTimestamp, options);
    scheduler.schedule(command);
    tick();
    assertEquals("RUNNING", command.result());
    assertEquals(options.axis() == Axis.STEER, steer);
    return command;
  }

  @ParameterizedTest
  @MethodSource("options")
  void slopeStepAndDeadline(Options options) {
    var command = start(options);
    double start = Timer.getTimestamp();
    double direction = 1;
    if (options.direction() == Direction.REVERSE) direction = -1;
    double seconds = 8;
    if (options.mode() == Mode.DYNAMIC) seconds = 3;
    while (scheduler.isRunning(command)) {
      double elapsed = Timer.getTimestamp() - start;
      assertTrue(elapsed <= seconds + .001);
      double expected = 4;
      if (options.mode() == Mode.QUASISTATIC) expected = .5 * elapsed;
      assertEquals(direction * expected, volts, 1e-6);
      tick();
    }
    assertEquals(seconds, Timer.getTimestamp() - start, .011);
    assertEquals("COMPLETE", command.result());
    assertTrue(sensors.odometry.stopped);
    assertEquals(0, volts);
  }

  @ParameterizedTest
  @MethodSource("options")
  void cancelAndFaultNeverStartNextStep(Options options) {
    var command = start(options);
    tick();
    scheduler.cancel(command);
    tick();
    assertEquals("CANCELLED", command.result());
    assertTrue(sensors.odometry.stopped);
    command = start(options);
    int writes = voltWrites;
    sensors.odometry.deviceReset = true;
    tick();
    tick();
    assertEquals("FAULT", command.result());
    assertEquals(writes, voltWrites);
    assertTrue(sensors.odometry.stopped);
  }
}
