// 自动命令工厂：按名构造自动命令并预览轨迹，缓存 Choreo 轨迹。
// 联盟来自容器统一入口（框架 MatchState）；Hold 锁轮，其余为轨迹跟随，未知名称停车。
package frc.robot.opmode.auto;

import frc.robot.commands.drive.FollowTrajectory;
import frc.robot.field.FieldTransforms;
import frc.robot.pathplanning.TrajectoryRepository;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;

/** 自动装配：预热轨迹缓存，按名取命令与预览；联盟与时钟由调用方注入。 */
public final class AutoFactory {
  private static final List<String> ROUTES = List.of("straight", "arc");

  private final TrajectoryRepository trajectories = new TrajectoryRepository();
  private final Drive drive;
  private final PoseState poseState;
  private final Supplier<Optional<Alliance>> alliance;
  private final DoubleSupplier clock;

  public AutoFactory(
      Drive drive,
      PoseState poseState,
      Supplier<Optional<Alliance>> alliance,
      DoubleSupplier clock) {
    this.drive = drive;
    this.poseState = poseState;
    this.alliance = alliance;
    this.clock = clock;
    trajectories.preload(ROUTES);
  }

  /** 供 OpMode 与测试按名取自动命令；Hold 锁轮，其余为轨迹跟随，未知名称停车。 */
  public Command command(String name) {
    if (name.equals("Hold")) {
      return drive.lockWheels();
    }
    if (ROUTES.contains(name) && trajectories.load(name).isPresent()) {
      return new FollowTrajectory(
          drive, poseState, name, () -> trajectories.load(name), alliance, true, clock);
    }
    return drive.run(coroutine -> drive.stop()).named("UnknownAuto");
  }

  /** 选中路线时在 disabled 周期预览轨迹位姿与名称，供 AdvantageScope 提前查看。 */
  public void preview(String name) {
    var trajectory = trajectories.load(name).orElse(null);
    if (trajectory == null) {
      return;
    }
    // 预览与运行用同一个换边；联盟未知时显示蓝方原轨迹。
    var known = alliance.get();
    boolean red = known.isPresent() && known.get() == Alliance.RED;
    Logger.recordOutput("Auto/Trajectory", FieldTransforms.forAlliance(trajectory, red).getPoses());
    Logger.recordOutput("Auto/Name", name);
  }
}
