// 读取并记录自动选择与联盟，按选择名创建对应自动命令。
// 选择名是外部查找键；定义表、命令工厂与路线分段都在这里。
package frc.robot.commands.auto;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.Constants;
import frc.robot.commands.drive.CharacterizeDrive;
import frc.robot.commands.drive.CharacterizeDrive.Options.*;
import frc.robot.commands.drive.DriveCommands;
import frc.robot.commands.drive.WheelRadiusCalibration;
import frc.robot.subsystems.drive.Drive;
import java.util.*;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import java.util.stream.Collectors;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringArrayPublisher;
import org.wpilib.networktables.StringSubscriber;

/** 自动选择器：读选择/联盟，按名称查表创建命令；选择在 initialize 冻结。 */
public final class AutoSelector implements AutoCloseable {
  public enum Kind {
    ACTIVITY,
    TRAJECTORY
  }

  public record Context(Drive drive, DoubleSupplier clock, Optional<Boolean> alliance) {}

  public record Definition(String name, Kind kind, Function<Context, SelectedAuto> factory) {}

  public record SelectedAuto(Command command, Optional<DoubleSupplier> progress) {
    public static SelectedAuto activity(Command command) {
      return new SelectedAuto(command, Optional.empty());
    }
  }

  @AutoLog
  public static class SelectionInputs {
    public String selected = "Hold";
    public boolean allianceKnown;
    public boolean red;
  }

  // 名称 → 命令的定义表；每次选择创建独立命令状态。
  public static final List<Definition> ALL =
      List.of(
          activity("Hold", c -> DriveCommands.lockWheels(c.drive()).withName("AutonomousHold")),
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

  public static final List<String> OPTIONS = ALL.stream().map(Definition::name).toList();
  public static final Map<String, Definition> BY_NAME =
      ALL.stream().collect(Collectors.toUnmodifiableMap(Definition::name, d -> d));

  private final SelectionInputsAutoLogged inputs = new SelectionInputsAutoLogged();
  private final StringSubscriber selection;
  private final StringArrayPublisher options;
  private final Drive drive;
  private final DoubleSupplier clock;

  public AutoSelector(Drive drive, DoubleSupplier clock) {
    this.drive = drive;
    this.clock = clock;
    var table = NetworkTableInstance.getDefault().getTable("Auto");
    selection = table.getStringTopic("Selected").subscribe(System.getProperty("frc.auto", "Hold"));
    options = table.getStringArrayTopic("Options").publish();
    options.set(OPTIONS.toArray(String[]::new));
  }

  public void readInputs() {
    inputs.selected = selection.get();
    var alliance = MatchState.getAlliance();
    inputs.allianceKnown = alliance.isPresent();
    inputs.red = alliance.orElse(Alliance.BLUE) == Alliance.RED;
    if (Constants.MODE == Constants.Mode.SIM && alliance.isEmpty()) {
      inputs.allianceKnown = true;
      inputs.red = System.getProperty("frc.sim.alliance", "blue").equals("red");
    }
    Logger.processInputs("Auto/Selection", inputs);
  }

  public SelectedAuto select() {
    var definition = BY_NAME.get(inputs.selected);
    if (definition == null) {
      return rejected(drive, "Unknown autonomous " + inputs.selected);
    }
    return definition.factory().apply(new Context(drive, clock, alliance()));
  }

  static SelectedAuto rejected(Drive drive, String error) {
    Logger.recordOutput("Auto/Error", error);
    var command =
        drive
            .runOnce(
                () -> {
                  drive.stop();
                  Logger.recordOutput("Auto/Result", "FAULT");
                })
            .withName("InvalidAuto");
    return SelectedAuto.activity(command);
  }

  public Optional<Boolean> alliance() {
    if (!inputs.allianceKnown) {
      return Optional.empty();
    }
    return Optional.of(inputs.red);
  }

  private static Definition activity(String name, Function<Context, Command> factory) {
    return new Definition(
        name, Kind.ACTIVITY, context -> SelectedAuto.activity(factory.apply(context)));
  }

  private static Definition characterization(
      String name, Mode mode, Axis axis, Direction direction) {
    var options = new CharacterizeDrive.Options(mode, axis, direction);
    return activity(name, c -> new CharacterizeDrive(c.drive(), c.clock(), options));
  }

  private static Definition route(String name, boolean continuous) {
    return new Definition(name, Kind.TRAJECTORY, c -> createRoute(c, name, continuous));
  }

  private static SelectedAuto createRoute(Context context, String name, boolean continuous) {
    List<AutoSequence.Segment> segments;
    // 只把轨迹读取/分段失败转成拒绝命令；内部错误保留原异常。
    try {
      var trajectory = new TrajectoryRepository(context.drive().profile()).load(name);
      segments = segments(trajectory, continuous);
    } catch (IllegalArgumentException | NoSuchElementException e) {
      return rejected(context.drive(), e.toString());
    }
    var command =
        new AutoSequence(
            context.drive(), segments, context.clock(), context::alliance, true, Map.of());
    command.setName("Auto-" + name);
    return new SelectedAuto(command, Optional.of(command::progress));
  }

  /** 把整条轨迹分成连续段或单段到位。 */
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

  @Override
  public void close() {
    selection.close();
    options.close();
  }
}
