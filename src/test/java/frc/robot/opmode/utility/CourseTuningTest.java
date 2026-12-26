// 通过受控的主循环时间重放候选输入，检查试值从禁用到启动的生命周期。
// 原生回环的重复消息可能被合并，任何版本号变化都不能代替有效续发。
package frc.robot.opmode.utility;

import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import frc.robot.commands.drive.FollowTrajectory.Reason;
import frc.robot.commands.drive.FollowTrajectory.Result;
import frc.robot.field.NavigationFixture;
import frc.robot.opmode.auto.AutoFactory;
import frc.robot.opmode.utility.CourseTuning.Option;
import frc.robot.pathplanning.GatedTrajectoryFollower.Tuning;
import frc.robot.pathplanning.PathfindingRig;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.FakeDriveIO;
import java.util.HashSet;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.Utility;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

class CourseTuningTest {
  private static final String BOOT = "a".repeat(32);
  private static final String TRIAL = "b".repeat(32);
  private final Tuning defaults = TrajectoryConstants.followerTuning();
  private final CourseTuning tuning = new CourseTuning();
  private final CourseTuningInputs inputs = new CourseTuningInputs();
  private long revision;
  private Option option = Option.SPRINT;

  CourseTuningTest() {
    inputs.boot = BOOT;
    inputs.mode = "SIM";
    inputs.team = 6766;
    inputs.registered = true;
    inputs.capture("", revision);
  }

  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
    DriverStationBackend.observeUserProgramStarting();
  }

  private JsonObject receipt() {
    return JsonParser.parseString(tuning.receipt()).getAsJsonObject();
  }

  private String state() {
    return receipt().get("state").getAsString();
  }

  private void tick(double now, boolean disabled) {
    tuning.update(inputs, now, option, defaults, disabled, true, true);
  }

  private void open() {
    tick(0, true);
    tick(.11, true);
    assertEquals("OPEN", state());
  }

  private String request(int step, int seq, int ack) {
    String route = "course-sprint|kpXy";
    if (option == Option.SLALOM) route = "course-slalom|kpHeading";
    if (option == Option.DOUBLE_EIGHT) route = "course-double-eight|kpXy";
    return "v1|" + BOOT + "|1|" + TRIAL + "|" + route + "|" + step + "|" + seq + "|" + ack;
  }

  private void submit(double now, String request) {
    inputs.capture(request, ++revision);
    tick(now, true);
  }

  private void accept(int step) {
    open();
    submit(.25, request(step, 2, 0));
    assertEquals("PENDING", state());
    assertEquals(2, receipt().get("firstSeq").getAsInt());
    submit(.5, request(step, 4, 2));
    assertEquals("ACCEPTED", state());
  }

  private void rejectedAtStart(double now) {
    tick(now, false);
    assertTrue(tuning.take("course-sprint", defaults).isEmpty());
    assertNotEquals("APPLIED", state());
  }

  @ParameterizedTest
  @ValueSource(ints = {-2, 0, 2})
  void locksOnlyOneGainAndConsumesTheWindowOnce(int step) {
    accept(step);
    tick(.6, false);
    var actual = tuning.take("course-sprint", defaults).orElseThrow();
    assertEquals(
        new Tuning(
            defaults.kpXy() * (1 + step * .025),
            defaults.kpHeading(),
            defaults.maxSpeedMetersPerSecond(),
            defaults.maxAccelMetersPerSecondSquared(),
            defaults.angularAccelRadiansPerSecondSquared(),
            defaults.advanceWindowSeconds(),
            defaults.correctionTimeoutSeconds(),
            defaults.sweepMaxStepMeters()),
        actual);
    tuning.applied(actual);
    assertEquals("APPLIED", state());
    inputs.capture(request(-1, 5, 2), ++revision);
    tick(.7, false);
    assertEquals("APPLIED", state());
    assertEquals(actual.kpXy(), receipt().get("kpXy").getAsDouble());
    tuning.ended(Result.SUCCESS, Reason.NONE);
    assertEquals("ENDED", state());
    tick(.8, true);
    tick(1, true);
    rejectedAtStart(1.01);
  }

  @Test
  void privatePracticeUtilitiesCannotBeSelectedAsAutos() {
    var names = new HashSet<String>();
    for (var entry : TuningOpModes.class.getDeclaredClasses()) {
      assertNull(entry.getAnnotation(Autonomous.class));
      var utility = entry.getAnnotation(Utility.class);
      assertEquals("Tuning", utility.group());
      assertTrue(names.add(utility.name()));
    }
    assertEquals(Set.of("tune-sprint", "tune-slalom", "tune-double-eight"), names);
    assertEquals(names, Set.copyOf(CourseTuning.UTILITIES));
    assertTrue(CourseTuningInputs.supported("SIM", 6766));
    assertTrue(CourseTuningInputs.supported("COMBAT_A", 6766));
    assertFalse(CourseTuningInputs.supported("COMBAT_A", 0));
    assertFalse(CourseTuningInputs.supported("COMBAT_B", 12429));
  }

  @Test
  void tuningRequiresPracticeDriverStationAndBlueAlliance() {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.notifyNewData();
    var blue = Optional.of(Alliance.BLUE);
    assertTrue(CourseTuning.stationReady(blue));
    assertFalse(CourseTuning.stationReady(Optional.empty()));
    assertFalse(CourseTuning.stationReady(Optional.of(Alliance.RED)));
    try {
      DriverStationSim.setFmsAttached(true);
      DriverStationSim.notifyNewData();
      assertFalse(CourseTuning.stationReady(blue));
      DriverStationSim.setFmsAttached(false);
      // notifyNewData 会把模拟驾驶站重新连上。这里只刷新框架缓存。
      DriverStationSim.setDsAttached(false);
      DriverStationBackend.refreshData();
      assertFalse(CourseTuning.stationReady(blue));
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setEStop(true);
      DriverStationSim.notifyNewData();
      assertFalse(CourseTuning.stationReady(blue));
    } finally {
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setEStop(false);
      DriverStationSim.notifyNewData();
    }
  }

  private static void driveTick(Drive drive) {
    SimHooks.stepTiming(.01);
    drive.readInputs();
    drive.publishState();
    drive.stopIfUnhealthy();
    Scheduler.getDefault().run();
  }

  @Test
  void attachingFmsDuringATrialCancelsAndStopsTheDrive() {
    var scheduler = Scheduler.getDefault();
    scheduler.cancelAll();
    SimHooks.pauseTiming();
    var io = new FakeDriveIO();
    var pose = new PoseState(Timer::getTimestamp);
    var blue = Optional.of(Alliance.BLUE);
    try (var layout = NavigationFixture.practiceLayout();
        var drive = new Drive(io, DriveConfig.combatA(), () -> false, Timer::getTimestamp, pose)) {
      DriverStationSim.setDsAttached(true);
      DriverStationSim.setRobotMode(RobotMode.UTILITY);
      DriverStationSim.setEnabled(true);
      DriverStationSim.notifyNewData();
      for (int i = 0; i < 3; i++) driveTick(drive);
      var factory =
          new AutoFactory(
              drive, pose, () -> blue, Timer::getTimestamp, layout, new PathfindingRig().planner);
      var limits = factory.defaultTuning(option.route).orElseThrow();
      accept(1);
      tuning.update(inputs, .6, option, limits, false, CourseTuning.stationReady(blue), true);
      var command = factory.command(option.route).forTrial(tuning);
      scheduler.schedule(command);
      driveTick(drive);
      driveTick(drive);
      assertEquals(Result.RUNNING, command.result());
      DriverStationSim.setFmsAttached(true);
      DriverStationSim.notifyNewData();
      tuning.update(inputs, .62, option, limits, false, CourseTuning.stationReady(blue), false);
      driveTick(drive);
      assertEquals(Result.CANCELLED, command.result());
      assertEquals(Reason.CANCELLED, command.reason());
      assertTrue(io.stopped);
    } finally {
      scheduler.cancelAll();
      DriverStationSim.setEnabled(false);
      DriverStationSim.setFmsAttached(false);
      DriverStationSim.notifyNewData();
      SimHooks.resumeTiming();
    }
  }

  private LogTable recordedInputs() {
    var root = new LogTable(0);
    root.getSubtable("RealMetadata").put("CourseTuningSchema", "1");
    var table = root.getSubtable("CourseTuning");
    inputs.toLog(table);
    return table;
  }

  @Test
  void replayRequiresCurrentSchemaIdentityAndCompleteInputs() {
    var replay = new CourseTuningInputs();
    var root = new LogTable(0);
    var table = root.getSubtable("CourseTuning");
    assertThrows(IllegalArgumentException.class, () -> replay.fromLog(table));
    inputs.toLog(table);
    assertThrows(IllegalArgumentException.class, () -> replay.fromLog(table));
    root.getSubtable("RealMetadata").put("CourseTuningSchema", "2");
    assertThrows(IllegalArgumentException.class, () -> replay.fromLog(table));
    root.getSubtable("RealMetadata").put("CourseTuningSchema", "1");
    table.put("Schema", 2);
    assertThrows(IllegalArgumentException.class, () -> replay.fromLog(table));
    var missing = recordedInputs();
    missing.getAll(false).remove("/CourseTuning/Request");
    assertNull(missing.get("Request"));
    assertThrows(IllegalArgumentException.class, () -> replay.fromLog(missing));
    inputs.registered = false;
    replay.fromLog(recordedInputs());
    assertFalse(replay.registered);
    assertEquals(BOOT, replay.boot);
    inputs.boot = "";
    assertThrows(
        IllegalArgumentException.class, () -> new CourseTuningInputs().fromLog(recordedInputs()));
  }

  @Test
  void neverCopiesOversizedRequestsToTheLog() {
    inputs.capture("汉".repeat(54), 1);
    assertTrue(inputs.oversized);
    var table = new LogTable(0);
    inputs.toLog(table);
    assertEquals("", table.get("Request", "missing"));
    inputs.capture("x".repeat(160), 2);
    assertFalse(inputs.oversized);
    inputs.capture("x".repeat(161), 3);
    assertTrue(inputs.oversized);
    assertEquals(161, inputs.length);
  }

  @Test
  void onTimeRenewalDoesNotLoseTheTrial() {
    accept(1);
    submit(1.999, request(1, 5, 2));
    tick(3.498, false);
    assertTrue(tuning.take("course-sprint", defaults).isPresent());
  }

  @Test
  void startupMustIgnoreAnExistingValueUntilTheWriterUpdates() {
    inputs.capture(request(1, 1, 0), ++revision);
    open();
    tick(.3, true);
    assertEquals("OPEN", state());
    rejectedAtStart(.5);
  }

  @Test
  void slalomUsesHeadingOnly() {
    option = Option.SLALOM;
    accept(-1);
    tick(.6, false);
    var actual = tuning.take("course-slalom", defaults).orElseThrow();
    assertEquals(defaults.kpXy(), actual.kpXy());
    assertEquals(defaults.kpHeading() * .975, actual.kpHeading());
  }

  @Test
  void validPacketAtStartStillWorksAfterStaleBrokenAcks() {
    accept(1);
    var accepted = receipt();
    submit(.56, request(1, 5, 1001).replace(BOOT, "c".repeat(32)));
    submit(.57, request(1, 6, 1001).replace("|1|" + TRIAL, "|99|" + TRIAL));
    assertEquals(accepted, receipt());
    inputs.capture(request(1, 7, 2), ++revision);
    tick(.6, false);
    assertEquals(5.125, tuning.take("course-sprint", defaults).orElseThrow().kpXy(), 1e-9);
  }

  @Test
  void anUnclaimedStartCantBeCarriedAcrossDisable() {
    accept(1);
    tick(.55, false);
    tick(.56, true);
    rejectedAtStart(.6);
  }

  @Test
  void edgeCannotArmOrExtendOrChangeATrial() {
    open();
    submit(.3, request(1, 1, 0));
    inputs.capture(request(1, 2, 1), ++revision);
    rejectedAtStart(.4);
  }

  @Test
  void edgeConflictRejectsAcceptedTrial() {
    accept(1);
    inputs.capture(request(-1, 5, 2), ++revision);
    rejectedAtStart(.6);
  }

  @Test
  void staleBootAndWindowCannotOverrideAValidOfferWithoutANewPacket() {
    accept(1);
    var accepted = receipt();
    submit(.6, request(-1, 6, 2).replace(BOOT, "c".repeat(32)));
    submit(.7, request(-1, 7, 2).replace("|1|" + TRIAL, "|89|" + TRIAL));
    assertEquals(accepted, receipt());
    tick(.8, false);
    assertEquals(5.125, tuning.take("course-sprint", defaults).orElseThrow().kpXy(), 1e-9);
  }

  @Test
  void anUnchangedOrOlderSequenceDoesNotRenewEvenWhenRevisionChanges() {
    accept(1);
    tick(1, true);
    submit(1.5, request(1, 4, 2));
    submit(1.99, request(1, 3, 2));
    inputs.capture(request(1, 5, 2), ++revision);
    rejectedAtStart(2);
  }

  @Test
  void aLateRenewalCannotReviveAnExpiredCandidate() {
    accept(1);
    submit(2, request(1, 5, 2));
    assertEquals("EXPIRED", receipt().get("reason").getAsString());
    rejectedAtStart(2.01);
  }

  @Test
  void absoluteBudgetSurvivesRegularRenewals() {
    accept(1);
    for (int i = 1; i <= 29; i++) submit(i + .25, request(1, i + 4, 2));
    submit(30.249, request(1, 34, 2));
    assertEquals("ACCEPTED", state());
    rejectedAtStart(30.25);
    assertEquals("EXPIRED", receipt().get("reason").getAsString());
  }

  @Test
  void firstOfferCannotWaitForever() {
    open();
    tick(10.109, true);
    assertEquals("OPEN", state());
    submit(.11 + 10, request(1, 1, 0));
    assertEquals("EXPIRED", receipt().get("reason").getAsString());
    submit(10.13, request(1, 1, 0));
    submit(10.14, request(1, 2, 1));
    rejectedAtStart(10.15);
  }

  @ParameterizedTest
  @ValueSource(strings = {"+1", "01", "3", "-3", "1|2"})
  void onlyCanonicalStepsCanBeApplied(String step) {
    open();
    submit(.25, request(1, 1, 0).replace("kpXy|1|", "kpXy|" + step + "|"));
    assertEquals("REJECTED", state());
    assertEquals("INVALID", receipt().get("reason").getAsString());
    rejectedAtStart(.3);
  }

  @ParameterizedTest
  @ValueSource(
      strings = {"route", "axis", "version", "trial", "overlong", "ack", "zero", "overflow"})
  void conflictingPacketsInvalidateTheCandidate(String problem) {
    accept(1);
    String raw = request(1, 5, 2);
    submit(
        .7,
        switch (problem) {
          case "route" -> raw.replace("course-sprint", "course-slalom");
          case "axis" -> raw.replace("kpXy", "kpHeading");
          case "version" -> raw.replace("v1", "v2");
          case "trial" -> raw.replace(TRIAL, "e".repeat(32));
          case "overlong" -> raw + "x".repeat(200);
          case "ack" -> request(1, 5, 1);
          case "zero" -> request(1, 0, 2);
          default -> request(1, 1001, 2);
        });
    String reason =
        switch (problem) {
          case "trial", "ack" -> "CONFLICT";
          default -> "INVALID";
        };
    assertEquals(reason, receipt().get("reason").getAsString());
    rejectedAtStart(.8);
  }

  @ParameterizedTest
  @ValueSource(
      strings = {
        "unregistered",
        "unknown",
        "other",
        "moving",
        "notReady",
        "differentOption",
        "unselected"
      })
  void admissionLossOnStartRequiresANewWindow(String loss) {
    accept(1);
    switch (loss) {
      case "unregistered" -> inputs.registered = false;
      case "unknown" -> {
        inputs.mode = "COMBAT_A";
        inputs.team = 0;
      }
      case "other" -> {
        inputs.mode = "COMBAT_B";
        inputs.team = 12429;
      }
      case "differentOption" -> option = Option.DOUBLE_EIGHT;
      case "unselected" -> option = null;
    }
    tuning.update(
        inputs, .6, option, defaults, false, !loss.equals("notReady"), !loss.equals("moving"));
    assertTrue(tuning.take("course-sprint", defaults).isEmpty());
  }

  @Test
  void readinessLossDuringMovementInvalidatesOnlyThisCommand() {
    accept(1);
    tick(.6, false);
    tuning.applied(tuning.take("course-sprint", defaults).orElseThrow());
    tuning.update(inputs, .7, option, defaults, false, true, false);
    assertTrue(tuning.allowed());
    tuning.update(inputs, .8, option, defaults, false, false, false);
    assertFalse(tuning.allowed());
  }

  @Test
  void replayOfRawInputsYieldsSameDecision() {
    var other = new CourseTuning();
    var replayed = new CourseTuningInputs();
    for (double t : List.of(0., .12, .25, .5, .61)) {
      if (t == .25) inputs.capture(request(-2, 1, 0), ++revision);
      if (t == .5) inputs.capture(request(-2, 2, 1), ++revision);
      replayed.fromLog(recordedInputs());
      tick(t, t < .6);
      other.update(replayed, t, option, defaults, t < .6, true, true);
      assertEquals(receipt(), JsonParser.parseString(other.receipt()));
    }
    assertEquals(
        tuning.take("course-sprint", defaults).orElseThrow(),
        other.take("course-sprint", defaults).orElseThrow());

    var changed = recordedInputs();
    changed.put("Boot", "c".repeat(32));
    assertThrows(IllegalArgumentException.class, () -> replayed.fromLog(changed));
  }
}
