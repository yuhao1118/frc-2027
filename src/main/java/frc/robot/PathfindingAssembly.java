// 把本车的物理能力、时间和观测接入实时寻路。只在有可用地图的在线模式启动搜索。
// 每台机器人共用一个规划器；目标与执行进度留给各次命令。
package frc.robot;

import com.pathplanner.lib.pathfinding.LocalADStar;
import com.pathplanner.lib.pathfinding.Pathfinder;
import frc.robot.Constants.Mode;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower;
import frc.robot.pathplanning.follower.PoseController;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.planner.RoutePlanner;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public record PathfindingAssembly(
    Drive drive,
    PoseState poseState,
    Supplier<Optional<Alliance>> alliance,
    DoubleSupplier clock,
    RoutePlanner planner) {
  public boolean blueAlliance() {
    return alliance.get().orElse(null) == Alliance.BLUE;
  }

  public boolean canRunPracticeAuto() {
    return blueAlliance() && !RobotState.isFMSAttached();
  }

  private static final class Search {
    static final Pathfinder INSTANCE = new LocalADStar();
  }

  public static RoutePlanner createPlanner(Mode mode, NavigationGrid grid, Drive drive) {
    var chassis = drive.driveModel();
    var config =
        TrajectoryConfig.fromDriveLimits(
            Drive.robotConfig(chassis),
            chassis.maxVelocity(),
            chassis.maxOmega(),
            chassis.maxSteerRate());
    Pathfinder search = null;

    if (grid.ready() && mode != Mode.REPLAY) {
      search = Search.INSTANCE;
    }

    var planner = new RoutePlanner(grid, config, search);

    if (search != null) {
      var sample = planner.warmUp();
      var controller = new PoseController(Constants.LOOP_PERIOD_SECONDS);
      var follower = new GatedTrajectoryFollower(sample, controller);
      follower.step(0, Pose2d.ZERO, new ChassisVelocities());
    }

    return planner;
  }
}
