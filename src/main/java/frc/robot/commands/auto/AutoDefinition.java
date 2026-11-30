// 用静态定义表关联自动选择名称、命令工厂与路径分段策略。
// 外部名称仅作查找键，每次选择创建独立的命令状态。
package frc.robot.commands.auto;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.commands.drive.*;
import frc.robot.commands.drive.CharacterizationOptions.*;
import frc.robot.subsystems.drive.Drive;
import java.util.*;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import java.util.stream.Collectors;
import org.wpilib.command2.Command;

/** 选择名是外部查找键；命令构造与路线布局都在这张表里。 */
public record AutoDefinition(
    String name, Kind kind, Function<Context, AutoSelector.SelectedAuto> factory) {
  public enum Kind {
    ACTIVITY,
    TRAJECTORY
  }

  public record Context(Drive drive, DoubleSupplier clock, Optional<Boolean> alliance) {}

  public static final List<AutoDefinition> ALL =
      List.of(
          activity("Hold", c -> new LockWheels(c.drive()).withName("AutonomousHold")),
          route("straight", false),
          route("arc", false),
          route("figure8", false),
          route("rotateTranslate", false),
          route("return", false),
          route("continuous", true),
          activity("WheelRadius", c -> new WheelRadiusCalibration(c.drive(), c.clock())),
          characterization(
              "SysIdDriveQuasistaticForward", Mode.QUASISTATIC, Axis.DRIVE, Direction.FORWARD),
          characterization(
              "SysIdDriveQuasistaticReverse", Mode.QUASISTATIC, Axis.DRIVE, Direction.REVERSE),
          characterization("SysIdDriveDynamicForward", Mode.DYNAMIC, Axis.DRIVE, Direction.FORWARD),
          characterization("SysIdDriveDynamicReverse", Mode.DYNAMIC, Axis.DRIVE, Direction.REVERSE),
          characterization(
              "SysIdSteerQuasistaticForward", Mode.QUASISTATIC, Axis.STEER, Direction.FORWARD),
          characterization(
              "SysIdSteerQuasistaticReverse", Mode.QUASISTATIC, Axis.STEER, Direction.REVERSE),
          characterization("SysIdSteerDynamicForward", Mode.DYNAMIC, Axis.STEER, Direction.FORWARD),
          characterization(
              "SysIdSteerDynamicReverse", Mode.DYNAMIC, Axis.STEER, Direction.REVERSE));

  public static final Map<String, AutoDefinition> BY_NAME =
      ALL.stream().collect(Collectors.toUnmodifiableMap(AutoDefinition::name, d -> d));

  private static AutoDefinition activity(String name, Function<Context, Command> factory) {
    return new AutoDefinition(
        name, Kind.ACTIVITY, context -> AutoSelector.SelectedAuto.activity(factory.apply(context)));
  }

  private static AutoDefinition characterization(
      String name, Mode mode, Axis axis, Direction direction) {
    var options = new CharacterizationOptions(mode, axis, direction);
    return activity(name, c -> new CharacterizeDrive(c.drive(), c.clock(), options));
  }

  private static AutoDefinition route(String name, boolean continuous) {
    return new AutoDefinition(name, Kind.TRAJECTORY, c -> createRoute(c, name, continuous));
  }

  private static AutoSelector.SelectedAuto createRoute(
      Context context, String name, boolean continuous) {
    List<AutoSequence.Segment> segments;
    // 只把外部轨迹读取/分段失败转成拒绝命令；内部装配错误保留原异常。
    try {
      var trajectory = new TrajectoryRepository(context.drive().profile()).load(name);
      segments = segments(trajectory, continuous);
    } catch (IllegalArgumentException | NoSuchElementException e) {
      return AutoSelector.rejected(context.drive(), e.toString());
    }
    var command =
        new AutoSequence(
            context.drive(), segments, context.clock(), context::alliance, true, Map.of());
    command.setName("Auto-" + name);
    return new AutoSelector.SelectedAuto(command, Optional.of(command::progress));
  }

  public static List<AutoSequence.Segment> segments(
      Trajectory<SwerveSample> trajectory, boolean continuous) {
    if (continuous) {
      return List.of(
          new AutoSequence.Segment(
              trajectory.getSplit(0).orElseThrow(), AutoSequence.Completion.CONTINUE),
          new AutoSequence.Segment(
              trajectory.getSplit(1).orElseThrow(), AutoSequence.Completion.SETTLE));
    }
    return List.of(new AutoSequence.Segment(trajectory, AutoSequence.Completion.SETTLE));
  }
}
