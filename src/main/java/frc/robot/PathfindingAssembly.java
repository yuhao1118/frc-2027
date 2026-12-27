// 把本车的物理能力、时间和观测接入实时寻路。只在有可用地图的在线模式启动搜索。
// 每台机器人共用一个规划器；目标与执行进度留给各次命令。
package frc.robot;

import com.pathplanner.lib.pathfinding.LocalADStar;
import com.pathplanner.lib.pathfinding.Pathfinder;
import frc.robot.Constants.Mode;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.input.TrajectoryConfig.Gains;
import frc.robot.pathplanning.planner.RoutePlanner;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public record PathfindingAssembly(
    Drive drive,
    PoseState poseState,
    Supplier<Optional<Alliance>> alliance,
    DoubleSupplier clock,
    RoutePlanner planner) {
  private static final double ROUTE_TOTAL_SECONDS = 14;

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
            chassis.maxSteerRate(),
            Drive.HEADING_ACCELERATION,
            new Gains(Drive.TRANSLATION_KP, Drive.HEADING_KP),
            ROUTE_TOTAL_SECONDS);
    Pathfinder search = null;

    if (grid.ready() && mode != Mode.REPLAY) {
      search = Search.INSTANCE;
    }

    var planner = new RoutePlanner(grid, config, search);

    if (search != null) {
      var sample = planner.warmUp();
      new GatedTrajectoryFollower(sample, config, config.gains())
          .step(0, Pose2d.ZERO, new ChassisVelocities());
    }

    return planner;
  }
}
