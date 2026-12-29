// 一次绑定底盘、定位、场地和规划器，按目标创建独占底盘的命令。
// 负责启动预热、调度前的候选采集和容器关闭时的停车。
package frc.robot.pathplanning;

import static frc.robot.Constants.LOOP_PERIOD_SECONDS;

import frc.robot.pathplanning.commands.BasePathfinding;
import frc.robot.pathplanning.commands.DirectDriveAlongLine;
import frc.robot.pathplanning.commands.DirectDriveToPose;
import frc.robot.pathplanning.commands.PathfindThroughPoses;
import frc.robot.pathplanning.commands.PathfindToPose;
import frc.robot.pathplanning.follower.GatedTrajectoryFollower;
import frc.robot.pathplanning.follower.PoseController;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import frc.robot.pathplanning.planner.RoutePlanner;
import frc.robot.robotstate.PoseState;
import frc.robot.subsystems.drive.Drive;
import java.util.List;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public final class Navigator {
  private final Drive drive;
  private final PoseState state;
  private final Field field;
  private final RoutePlanner planner;
  private final DoubleSupplier clock;
  private final PoseController controller = new PoseController(LOOP_PERIOD_SECONDS);
  private final BasePathfinding pathfinding;

  public Navigator(
      Drive drive, PoseState state, Field field, RoutePlanner planner, DoubleSupplier clock) {
    this.drive = drive;
    this.state = state;
    this.field = field;
    this.planner = planner;
    this.clock = clock;
    pathfinding = new BasePathfinding(drive, state, planner, clock, controller);
  }

  /** 已知净空时直接对位，到位后持续保持。 */
  public DirectDriveToPose directDriveToPose(Pose2d goal) {
    return new DirectDriveToPose(drive, state, goal, clock, field);
  }

  /** 在已知净空区域沿目标轴纠偏，调用方用 withDriverInput 提供进退输入。 */
  public DirectDriveAlongLine directDriveAlongLine(Pose2d target) {
    return new DirectDriveAlongLine(drive, state, target, clock);
  }

  /** 从启动时的实测位置寻路，到达目标并停稳后结束。 */
  public PathfindToPose pathfindToPose(Pose2d goal) {
    return new PathfindToPose(pathfinding, goal);
  }

  /** 依次接齐所有门，再沿整条时间轨迹通过，最后一门停车。 */
  public PathfindThroughPoses pathfindThroughPoses(List<Point> points) {
    return new PathfindThroughPoses(pathfinding, points);
  }

  // 只用合成直线预热建轨与速度计算，不提交搜索或运动请求。
  public void warmUp() {
    var route = planner.warmUp();
    var follower = new GatedTrajectoryFollower(route, controller);
    follower.step(0, Pose2d.ZERO, new ChassisVelocities(), Pose2d.ZERO);
  }

  public void readInputs() {
    var inputs = planner.pollInputs();
    Logger.processInputs("Pathfinding/Inputs", inputs);
  }

  public void stop() {
    pathfinding.stop();
  }
}
