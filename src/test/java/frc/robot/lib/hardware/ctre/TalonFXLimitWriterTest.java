// 用闩锁区分尚在排队、已到设备和已由主循环确认三种时刻。
// 只在测试中等队列排空，确认时走与生产相同的输入和输出路径。
package frc.robot.lib.hardware.ctre;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter.Limit;
import java.util.ArrayList;
import java.util.List;
import java.util.OptionalDouble;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.*;
import org.wpilib.hardware.hal.HAL;

class TalonFXLimitWriterTest {
  private static final OptionalDouble NORMAL = OptionalDouble.empty();
  private static final OptionalDouble UP = OptionalDouble.of(30);
  private static final OptionalDouble CRITICAL = OptionalDouble.of(8);
  private final ExecutorService worker = Executors.newSingleThreadExecutor();
  private final TalonFXLimitWriter writer = new TalonFXLimitWriter(worker);
  private final TalonFXPower.Inputs inputs = new TalonFXPower.Inputs(1);
  private final List<CurrentLimitsConfigs> writes = new ArrayList<>();
  private final CountDownLatch started = new CountDownLatch(1);
  private final CountDownLatch release = new CountDownLatch(1);
  private StatusCode result = StatusCode.OK;
  private boolean block;
  private boolean enabledLimit = true;
  private StatusCode baseline = StatusCode.OK;
  private Limit motor;

  @BeforeAll
  static void init() {
    assertTrue(HAL.initialize());
  }

  private Limit bind() {
    return writer
    .new Limit(
        "test",
        group -> {
          group
              .withStatorCurrentLimit(85)
              .withSupplyCurrentLimitEnable(enabledLimit)
              .withSupplyCurrentLimit(40)
              .withSupplyCurrentLowerTime(.7)
              .withSupplyCurrentLowerLimit(21);
          return baseline;
        },
        group -> {
          if (block) pauseWrite();
          writes.add(group);
          return result;
        });
  }

  @BeforeEach
  void setup() {
    motor = bind();
  }

  @AfterEach
  void close() {
    release.countDown();
    writer.close();
    motor.close();
  }

  private void pauseWrite() {
    started.countDown();
    try {
      if (!release.await(2, TimeUnit.SECONDS)) throw new IllegalStateException("写入未被释放");
    } catch (InterruptedException closing) {
      Thread.currentThread().interrupt();
    }
  }

  private void read() {
    motor.readInputs(inputs, 0, true, false, false);
  }

  private void finish() throws Exception {
    worker.submit(() -> {}).get(2, TimeUnit.SECONDS);
    read();
  }

  @Test
  void queuedTargetsCoalesceAndSteadyStateWritesNothing() throws Exception {
    worker.execute(this::pauseWrite);
    assertTrue(started.await(2, TimeUnit.SECONDS));
    motor.request(UP);
    for (int i = 0; i < 1000; i++) motor.request(CRITICAL);
    release.countDown();
    finish();
    for (int i = 0; i < 1000; i++) motor.request(CRITICAL);
    finish();
    assertEquals(1, writes.size());
    assertEquals(8, writes.getFirst().SupplyCurrentLimit);
    motor.request(NORMAL);
    finish();
    motor.request(OptionalDouble.of(60));
    finish();
    assertEquals(2, writes.size());
    assertEquals(40, writes.getLast().SupplyCurrentLimit);
    for (var group : writes) {
      assertEquals(85, group.StatorCurrentLimit);
      assertEquals(.7, group.SupplyCurrentLowerTime);
      assertEquals(21, group.SupplyCurrentLowerLimit);
      assertTrue(group.SupplyCurrentLimitEnable);
    }
  }

  @Test
  void returningToBaselineBeforeStartSkipsQueuedWrite() throws Exception {
    worker.execute(this::pauseWrite);
    assertTrue(started.await(2, TimeUnit.SECONDS));
    motor.request(UP);
    motor.request(NORMAL);
    release.countDown();
    finish();
    assertTrue(writes.isEmpty());
  }

  @Test
  void disabledBaselineIsRestoredExactly() throws Exception {
    motor.close();
    enabledLimit = false;
    motor = bind();
    motor.request(UP);
    finish();
    motor.request(NORMAL);
    finish();
    assertTrue(writes.getFirst().SupplyCurrentLimitEnable);
    assertFalse(writes.getLast().SupplyCurrentLimitEnable);
    assertEquals(40, writes.getLast().SupplyCurrentLimit);
  }

  @Test
  void missingBaselineNeverOverwritesUnknownGroup() throws Exception {
    motor.close();
    baseline = StatusCode.RxTimeout;
    motor = bind();
    motor.request(CRITICAL);
    motor.readInputs(inputs, 0, true, true, true);
    motor.request(UP);
    finish();
    assertTrue(writes.isEmpty());
    assertTrue(Double.isNaN(inputs.limitConfirmedAmps[0]));
    assertEquals("BASELINE_RxTimeout", inputs.limitStatus[0]);
  }

  @Test
  void timeoutOnlyAllowsTighteningUntilDisable() throws Exception {
    result = StatusCode.RxTimeout;
    motor.request(UP);
    finish();
    assertTrue(Double.isNaN(inputs.limitConfirmedAmps[0]));
    assertEquals("RxTimeout", inputs.limitStatus[0]);
    motor.request(UP);
    motor.request(NORMAL);
    finish();
    assertEquals(1, writes.size());
    result = StatusCode.OK;
    motor.request(CRITICAL);
    finish();
    assertEquals(8, inputs.limitConfirmedAmps[0]);
    motor.request(UP);
    finish();
    assertEquals(2, writes.size());
    motor.readInputs(inputs, 0, true, false, true);
    motor.request(UP);
    finish();
    motor.readInputs(inputs, 0, true, false, true);
    motor.request(UP);
    finish();
    assertEquals(30, inputs.limitConfirmedAmps[0]);
    assertEquals(3, writes.size());
  }

  @Test
  void inFlightWriteIsCorrectedByNextOutputEvenAfterReturningToOriginal() throws Exception {
    block = true;
    motor.request(UP);
    assertTrue(started.await(2, TimeUnit.SECONDS));
    read();
    motor.request(NORMAL);
    assertEquals(40, inputs.limitConfirmedAmps[0]);
    assertTrue(writes.isEmpty());
    release.countDown();
    finish();
    assertEquals(30, inputs.limitConfirmedAmps[0]);
    assertEquals(1, writes.size());
    motor.request(NORMAL);
    finish();
    assertEquals(40, inputs.limitConfirmedAmps[0]);
    assertEquals(2, writes.size());
  }

  @Test
  void criticalDuringRelaxationWinsAtNextOutput() throws Exception {
    motor.request(UP);
    finish();
    block = true;
    motor.request(NORMAL);
    assertTrue(started.await(2, TimeUnit.SECONDS));
    motor.request(CRITICAL);
    release.countDown();
    finish();
    assertEquals(40, inputs.limitConfirmedAmps[0]);
    motor.request(CRITICAL);
    finish();
    assertEquals(8, inputs.limitConfirmedAmps[0]);
  }

  @Test
  void ignoresPreResetResultAndResyncsOnReconnect() throws Exception {
    block = true;
    motor.request(UP);
    assertTrue(started.await(2, TimeUnit.SECONDS));
    motor.readInputs(inputs, 0, true, true, false);
    motor.request(UP);
    release.countDown();
    finish();
    assertTrue(Double.isNaN(inputs.limitConfirmedAmps[0]));
    motor.request(UP);
    finish();
    assertEquals(2, writes.size());
    motor.readInputs(inputs, 0, false, false, false);
    motor.request(CRITICAL);
    finish();
    assertEquals(2, writes.size());
    motor.request(UP);
    finish();
    assertEquals(3, writes.size());
  }

  @Test
  void oneFailedMotorDoesNotPreventOthersFromConfirming() throws Exception {
    result = StatusCode.RxTimeout;
    var other = new TalonFXPower.Inputs(1);
    try (var peer = writer.new Limit("peer", group -> StatusCode.OK, group -> StatusCode.OK)) {
      motor.request(UP);
      peer.request(UP);
      finish();
      peer.readInputs(other, 0, true, false, false);
      assertTrue(Double.isNaN(inputs.limitConfirmedAmps[0]));
      assertEquals(30, other.limitConfirmedAmps[0]);
      assertEquals("OK", other.limitStatus[0]);
    }
  }

  @Test
  void closeStopsPendingWritesAndDrainsInFlight() throws Exception {
    block = true;
    try (var queued =
        writer
        .new Limit(
            "queued",
            group -> StatusCode.OK,
            group -> {
              writes.add(group);
              return StatusCode.OK;
            })) {
      motor.request(UP);
      assertTrue(started.await(2, TimeUnit.SECONDS));
      queued.request(UP);
      writer.close();
      assertTrue(worker.isTerminated());
      assertEquals(1, writes.size());
    }
  }
}
