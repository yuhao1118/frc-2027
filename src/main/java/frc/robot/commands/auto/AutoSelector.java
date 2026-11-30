// 读取自动选择与联盟，按选择名创建对应自动命令。
// 选择名是外部查找键；定义表、命令工厂与轨迹预热都在这里。
package frc.robot.commands.auto;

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

/** 自动选择器：读选择/联盟，按名称查表创建命令；上电预载轨迹，选择在 initialize 冻结。 */
public final class AutoSelector implements AutoCloseable {
  public enum Kind {
    ACTIVITY,
    TRAJECTORY
  }

  public record Context(
      Drive drive,
      DoubleSupplier clock,
      Optional<Boolean> alliance,
      TrajectoryRepository trajectories) {}

  public record Definition(String name, Kind kind, Function<Context, SelectedAuto> factory) {}

  public record SelectedAuto(Command command) {
    public static SelectedAuto activity(Command command) {
      return new SelectedAuto(command);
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

  public static final Map<String, Definition> BY_NAME =
      ALL.stream().collect(Collectors.toUnmodifiableMap(Definition::name, d -> d));

  private final SelectionInputsAutoLogged inputs = new SelectionInputsAutoLogged();
  private final StringSubscriber selection;
  private final StringArrayPublisher options;
  private final Drive drive;
  private final DoubleSupplier clock;
  private final TrajectoryRepository trajectories = new TrajectoryRepository();

  public AutoSelector(Drive drive, DoubleSupplier clock) {
    this.drive = drive;
    this.clock = clock;
    var table = NetworkTableInstance.getDefault().getTable("Auto");
    selection = table.getStringTopic("Selected").subscribe(System.getProperty("frc.auto", "Hold"));
    options = table.getStringArrayTopic("Options").publish();
    // 上电预载所有轨迹：自动开始只取缓存，不在 autonomousInit 读文件。
    trajectories.preload(
        ALL.stream().filter(d -> d.kind() == Kind.TRAJECTORY).map(Definition::name).toList());
    options.set(selectableOptions().toArray(String[]::new));
  }

  /** 活动项始终可选；轨迹项只在预载成功时可选，避免列出必定失败的自动。 */
  private List<String> selectableOptions() {
    var selectable = new ArrayList<String>();
    for (var definition : ALL) {
      if (definition.kind() == Kind.ACTIVITY || trajectories.load(definition.name()).isPresent()) {
        selectable.add(definition.name());
      }
    }
    return selectable;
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
    return definition.factory().apply(new Context(drive, clock, alliance(), trajectories));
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
    // 只把轨迹缺失或构造失败转成拒绝命令；不预校验字节或运动学。
    try {
      if (context.trajectories().load(name).isEmpty()) {
        return rejected(context.drive(), "Missing trajectory " + name);
      }
      var command = new AutoSequence(context.drive(), name, continuous, context::alliance, true);
      command.setName("Auto-" + name);
      return new SelectedAuto(command);
    } catch (RuntimeException e) {
      return rejected(context.drive(), "Auto " + name + ": " + e);
    }
  }

  @Override
  public void close() {
    selection.close();
    options.close();
  }
}
