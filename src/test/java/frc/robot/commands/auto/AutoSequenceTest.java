// 验证自动连续段、事件、终点收敛及取消生命周期。
// 显式时钟与独立物理模型提供可复现的命令执行证据。
package frc.robot.commands.auto;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.*;
import frc.robot.commands.drive.CharacterizationOptions;
import frc.robot.commands.drive.CharacterizeDrive;
import frc.robot.config.robots.Profiles;
import frc.robot.subsystems.drive.*;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.*;
import java.util.concurrent.atomic.*;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

class AutoSequenceTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  private static void tick(Drive drive, AtomicReference<Double> time) {
    time.set(time.get() + .01);
    drive.readInputs();
    drive.updateLocalization();
  }

  @Test
  void bothModelsAndAllPathsTrackIndependentTruthAndSettle() throws Exception {
    // 两台模型逐路径建立独立真值，事件计数按原始轨迹语义检查。
    for (var p : List.of(Profiles.primary(), Profiles.secondary())) {
      for (String path :
          List.of("straight", "arc", "figure8", "rotateTranslate", "return", "continuous")) {
        var t = new TrajectoryRepository(p).load(path);
        var time = new AtomicReference<>(0.0);
        var io = new DriveIOSim(p, time::get, 9);
        io.world().place(t.getInitialPose(false).orElseThrow(), 0);
        try (var drive = new Drive(io, p, time::get, () -> false)) {
          tick(drive, time);
          var segments = AutoDefinition.segments(t, path.equals("continuous"));
          var count = new AtomicInteger();
          var c =
              new AutoSequence(
                  drive,
                  segments,
                  time::get,
                  () -> Optional.of(false),
                  true,
                  Map.of("midpoint", count::incrementAndGet));
          c.initialize();

          double squared = 0;
          double max = 0;
          int samples = 0;
          var trace = new StringBuilder("t,x,y,vx,vy,execvx,execvy,battery\n");
          for (int i = 0; i < t.getTotalTime() * 100 + 120 && !c.isFinished(); i++) {
            tick(drive, time);
            c.execute();
            double e =
                io.world()
                    .pose()
                    .getTranslation()
                    .getDistance(
                        t.sampleAt(Math.min(time.get() - .01, t.getTotalTime()), false)
                            .orElseThrow()
                            .getPose()
                            .getTranslation());
            squared += e * e;
            max = Math.max(max, e);
            samples++;
            trace
                .append(time.get())
                .append(",")
                .append(io.world().pose().getX())
                .append(",")
                .append(io.world().pose().getY())
                .append(",")
                .append(drive.getVelocity().vx)
                .append(",")
                .append(drive.getVelocity().vy)
                .append(",")
                .append(drive.executableVelocity().vx)
                .append(",")
                .append(drive.executableVelocity().vy)
                .append(",")
                .append(io.world().batteryVolts())
                .append("\n");
          }

          // 先保存误差轨迹，再分别检查结束状态、整段误差和停点精度。
          Files.createDirectories(Path.of("build/validation"));
          Files.writeString(Path.of("build/validation/" + p.id() + "-" + path + ".csv"), trace);
          assertEquals(
              AutoSequence.Result.SUCCESS,
              c.result(),
              p.id()
                  + "/"
                  + path
                  + " estimate="
                  + drive.getPose()
                  + " truth="
                  + io.world().pose()
                  + " velocity="
                  + drive.getVelocity()
                  + " target="
                  + t.getFinalPose(false));
          c.end(false);
          assertTrue(Math.sqrt(squared / samples) <= .08, p.id() + "/" + path + " RMS");
          assertTrue(max <= .2, p.id() + "/" + path + " max=" + max);
          assertTrue(
              io.world()
                      .pose()
                      .getTranslation()
                      .getDistance(t.getFinalPose(false).orElseThrow().getTranslation())
                  < .05);
          assertTrue(
              Math.abs(
                      io.world()
                          .pose()
                          .getRotation()
                          .minus(t.getFinalPose(false).orElseThrow().getRotation())
                          .getDegrees())
                  < 2);
          // Choreo splits may include a boundary event on both slices; semantic callback is once
          // per original marker.
          assertEquals(1, count.get(), path + " event count");
        }
      }
    }
  }

  @Test
  void unknownAllianceFaultsCancellationAndClockGapStopOutputs() {
    var p = Profiles.primary();
    var t = new TrajectoryRepository(p).load("straight");
    var time = new AtomicReference<>(0.0);
    var io = new DriveIOSim(p, time::get, 10);
    try (var drive = new Drive(io, p, time::get, () -> false)) {
      tick(drive, time);
      var segments = List.of(new AutoSequence.Segment(t, AutoSequence.Completion.SETTLE));
      var unknown = new AutoSequence(drive, segments, time::get, Optional::empty, true, Map.of());
      unknown.initialize();
      assertEquals(AutoSequence.Result.UNKNOWN_ALLIANCE, unknown.result());
      unknown.end(false);
      var valid =
          new AutoSequence(drive, segments, time::get, () -> Optional.of(false), true, Map.of());
      valid.initialize();
      tick(drive, time);
      valid.execute();
      valid.end(true);
      assertEquals(AutoSequence.Result.CANCELLED, valid.result());
      valid.initialize();
      time.set(time.get() + .1);
      drive.readInputs();
      drive.updateLocalization();
      valid.execute();
      assertEquals(AutoSequence.Result.FAULT, valid.result());
      valid.end(false);
    }
  }

  @Test
  void pauseResumeRepeatAndContinuousBoundaryDoNotStopOrRepeatEvents() {
    // 连续段共享一次自动生命周期，暂停只冻结进度而不重复事件。
    var p = Profiles.primary();
    var t = new TrajectoryRepository(p).load("continuous");
    var time = new AtomicReference<>(0.0);
    var io = new DriveIOSim(p, time::get, 11);
    io.world().place(t.getInitialPose(false).orElseThrow(), 0);
    var events = new AtomicInteger();
    try (var drive = new Drive(io, p, time::get, () -> false)) {
      tick(drive, time);
      var c =
          new AutoSequence(
              drive,
              List.of(
                  new AutoSequence.Segment(
                      t.getSplit(0).orElseThrow(), AutoSequence.Completion.CONTINUE),
                  new AutoSequence.Segment(
                      t.getSplit(1).orElseThrow(), AutoSequence.Completion.SETTLE)),
              time::get,
              () -> Optional.of(false),
              true,
              Map.of("midpoint", events::incrementAndGet));
      c.initialize();
      for (int i = 0; i < 20; i++) {
        tick(drive, time);
        c.execute();
      }
      double progress = c.progress();

      c.pause();
      for (int i = 0; i < 20; i++) {
        tick(drive, time);
        c.execute();
      }
      assertEquals(progress, c.progress());

      c.resume();
      double boundarySpeed = 0;
      for (int i = 0; i < 700 && !c.isFinished(); i++) {
        tick(drive, time);
        c.execute();
        if (Math.abs(time.get() - 3.21) < .011) {
          boundarySpeed = drive.getVelocity().vx;
        }
      }
      assertEquals(AutoSequence.Result.SUCCESS, c.result());
      assertTrue(boundarySpeed > .5);
      assertEquals(1, events.get());
      c.end(false);

      // 重新摆放物理真值，再次运行同一命令必须重置事件状态。
      io.world().place(t.getInitialPose(false).orElseThrow(), time.get());
      c.initialize();
      for (int i = 0; i < 720 && !c.isFinished(); i++) {
        tick(drive, time);
        c.execute();
      }
      assertEquals(AutoSequence.Result.SUCCESS, c.result());
      assertEquals(2, events.get());
      c.end(false);
    }
  }

  @Test
  void rawVoltageCharacterizationIsDistinctFromVelocityControl() {
    var p = Profiles.primary();
    var time = new AtomicReference<>(0.0);
    var io = new DriveIOSim(p, time::get, 12);
    try (var drive = new Drive(io, p, time::get, () -> false)) {
      tick(drive, time);
      var options =
          new CharacterizationOptions(
              CharacterizationOptions.Mode.DYNAMIC,
              CharacterizationOptions.Axis.DRIVE,
              CharacterizationOptions.Direction.FORWARD);
      var c = new CharacterizeDrive(drive, time::get, options);
      c.initialize();
      for (int i = 0; i < 100; i++) {
        tick(drive, time);
        c.execute();
      }
      assertTrue(io.world().pose().getX() > .3);
      assertEquals(4, io.world().driveVolts()[0], 1e-6);
      c.end(true);
      double x = io.world().pose().getX();
      for (int i = 0; i < 100; i++) {
        tick(drive, time);
      }
      assertTrue(io.world().pose().getX() - x < .5);
    }
  }

  @Test
  void invalidSamplesModelsAndMissingFilesAreRejectedBeforeMotion() {
    var p = Profiles.primary();
    assertThrows(IllegalArgumentException.class, () -> new TrajectoryRepository(p).load("absent"));
    var good = new TrajectoryRepository(p).load("straight");
    var bad = new ArrayList<>(good.samples());
    bad.set(1, new SwerveSample(.01, 2, 2, 0, 20, 0, 0, 0, 0, 0, new double[4], new double[4]));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            TrajectoryRepository.validate(new Trajectory<>("bad", bad, List.of(0), List.of()), p));
  }
}
