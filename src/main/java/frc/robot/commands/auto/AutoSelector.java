// 读取并记录自动选择与联盟，在开始时创建对应的自动命令。
// 选择输入可以回放，路径校验和执行状态由自动模块负责。
package frc.robot.commands.auto;

import frc.robot.Constants;
import frc.robot.subsystems.drive.Drive;
import java.util.*;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringArrayPublisher;
import org.wpilib.networktables.StringSubscriber;

/** 已记录的选择与联盟在 initialize 冻结；选择变更只影响下次运行。 */
public final class AutoSelector implements AutoCloseable {
  public static final List<String> OPTIONS =
      AutoDefinition.ALL.stream().map(AutoDefinition::name).toList();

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
    var definition = AutoDefinition.BY_NAME.get(inputs.selected);
    if (definition == null) {
      return rejected(drive, "Unknown autonomous " + inputs.selected);
    }
    var context = new AutoDefinition.Context(drive, clock, alliance());
    return definition.factory().apply(context);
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

  @Override
  public void close() {
    selection.close();
    options.close();
  }
}
