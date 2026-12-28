// 从实测位置绕障到一个终点。Auto 和按住 Back 都只提交一次搜索。
// 近距离也等搜索结果，已确认净空的直接对位由调用方另选 DirectDriveToPose。
package frc.robot.commands.drive;

import frc.robot.PathfindingAssembly;
import frc.robot.controls.DriverControls;
import frc.robot.pathplanning.execution.ExecutionLog;
import frc.robot.pathplanning.execution.MotionChecks;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Coroutine;
import org.wpilib.math.geometry.Pose2d;

public final class PathfindToPose extends PathfindCommand {
  private final Pose2d target;

  public PathfindToPose(PathfindingAssembly robot, String name, Pose2d target) {
    this(robot, name, target, null);
  }

  public PathfindToPose(
      PathfindingAssembly robot, String name, Pose2d target, DriverControls controls) {
    var map = robot.planner().map();
    var log = new ExecutionLog(name, target, List.of(), controls != null);

    boolean valid =
        map.ready()
            && Double.isFinite(target.getRotation().getRadians())
            && map.isCellFree(target.getTranslation());
    super(robot, new MotionChecks(map, null), log, valid, controls);
    this.target = target;
  }

  @Override
  boolean navigate(Coroutine cycle) {
    planner.start(pose, target);
    var route = awaitRoute(cycle);

    if (route == null) {
      return false;
    }

    Logger.recordOutput("Pathfinding/Trajectory", route.poses());
    return follow(cycle, route, null);
  }
}
