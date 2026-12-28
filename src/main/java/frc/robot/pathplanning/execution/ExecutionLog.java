// 菜单和手柄共用一套寻路记录。Name 标识目标，Source 区分启动入口。
// 只使用本拍已经作出的决定，不重新读传感器或采样。
package frc.robot.pathplanning.execution;

import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Step;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.input.RouteGoal.Point;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;

public final class ExecutionLog {
  private final RouteGoal goal;
  private final String source;
  private boolean previewing;

  public ExecutionLog(RouteGoal goal, String source) {
    this.goal = goal;
    this.source = source;
  }

  public void recordPreview(boolean ready) {
    if (!previewing) {
      recordTask();
      Logger.recordOutput("Pathfinding/TargetPose", goal.target());
      Logger.recordOutput("Pathfinding/Stage", "PREVIEW");
      Logger.recordOutput("Pathfinding/Result", "");
      previewing = true;
    }

    Logger.recordOutput("Pathfinding/Ready", ready);
  }

  public void clearPreview() {
    if (!previewing) {
      return;
    }

    previewing = false;
    Logger.recordOutput("Pathfinding/Stage", "INACTIVE");
    Logger.recordOutput("Pathfinding/Ready", false);
    Logger.recordOutput("Pathfinding/Name", "");
    Logger.recordOutput("Pathfinding/GoalPose", Pose2d.ZERO);
    Logger.recordOutput("Pathfinding/TargetPose", Pose2d.ZERO);
    Logger.recordOutput("Pathfinding/Waypoints", new Pose2d[0]);
  }

  public void recordStart(boolean ready) {
    previewing = false;
    recordTask();
    Logger.recordOutput("Pathfinding/Ready", ready);
    Logger.recordOutput("Pathfinding/Result", "RUNNING");
  }

  // 切换目标或重新发车时，上一趟的参考和增益不再有效。
  private void recordTask() {
    Logger.recordOutput("Pathfinding/Name", goal.name());
    Logger.recordOutput("Pathfinding/Source", source);
    Logger.recordOutput("Pathfinding/GoalPose", goal.target());
    Logger.recordOutput(
        "Pathfinding/Waypoints", goal.points().stream().map(Point::pose).toArray(Pose2d[]::new));
    Logger.recordOutput("Pathfinding/Trajectory", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/Passed", 0);
    Logger.recordOutput("Pathfinding/Phase", 0.);
    Logger.recordOutput("Pathfinding/KpXy", 0.);
    Logger.recordOutput("Pathfinding/KpHeading", 0.);
    Logger.recordOutput("Pathfinding/ErrorMeters", 0.);
    Logger.recordOutput("Pathfinding/GenerationError", "");
  }

  public void recordPlanning(Pose2d start) {
    Logger.recordOutput("Pathfinding/TargetPose", start);
    Logger.recordOutput("Pathfinding/Stage", "WAITING");
  }

  public void recordFeedback(double kpXy, double kpHeading) {
    Logger.recordOutput("Pathfinding/KpXy", kpXy);
    Logger.recordOutput("Pathfinding/KpHeading", kpHeading);
  }

  public void recordReference(Step step) {
    Logger.recordOutput("Pathfinding/Phase", step.phaseSeconds());
    Logger.recordOutput("Pathfinding/TargetPose", step.reference().pose);
    Logger.recordOutput("Pathfinding/ErrorMeters", step.errorMeters());

    if (step.clamped()) {
      Logger.recordOutput("Pathfinding/Stage", "SETTLING");
    } else {
      Logger.recordOutput("Pathfinding/Stage", "FOLLOWING");
    }
  }

  public void recordExit(String result) {
    Logger.recordOutput("Pathfinding/Stage", "EXIT");
    Logger.recordOutput("Pathfinding/Result", result);
  }
}
