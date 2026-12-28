// 记录预览、提交、跟随与退出。只使用本拍已经作出的决定，不重新读传感器或采样。
// 菜单任务沿用 Auto 显示，手柄寻路只写 Pathfinding。
package frc.robot.pathplanning.execution;

import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Step;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.input.TrajectoryConfig.Gains;
import frc.robot.pathplanning.planner.TrajectorySegment;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;

public final class ExecutionLog {
  private final RouteGoal goal;
  private final TrajectoryConfig model;
  private final NavigationGrid map;
  private final boolean fromMenu;
  private boolean previewing;
  private long runStart;
  private long stepStart;

  public ExecutionLog(
      RouteGoal goal, TrajectoryConfig model, NavigationGrid map, boolean fromMenu) {
    this.goal = goal;
    this.model = model;
    this.map = map;
    this.fromMenu = fromMenu;
  }

  public void recordPreview(Pose2d pose, int request, boolean ready) {
    if (!previewing) {
      recordTask();
      Logger.recordOutput("Pathfinding/Trajectory", new Pose2d[0]);
      Logger.recordOutput("Pathfinding/TargetPose", goal.target());
    }

    previewing = true;
    Logger.recordOutput("Pathfinding/Stage", "PREVIEW");
    Logger.recordOutput("Pathfinding/PreviewPose", pose);
    recordReadiness(request, ready);

    resetAuto();
  }

  public void clearPreview() {
    if (!previewing) {
      return;
    }

    previewing = false;
    Logger.recordOutput("Pathfinding/Stage", "INACTIVE");
    Logger.recordOutput("Pathfinding/Ready", false);
    Logger.recordOutput("Pathfinding/TargetPose", Pose2d.ZERO);

    Logger.recordOutput("Auto/Name", "");
    Logger.recordOutput("Auto/TargetPose", Pose2d.ZERO);
  }

  public void recordStart(Pose2d pose, int request, boolean ready) {
    runStart = System.nanoTime();
    previewing = false;
    recordTask();
    Logger.recordOutput("Pathfinding/Passed", 0);
    Logger.recordOutput("Pathfinding/Interval", 0);

    // 先清掉上一趟的增益。交付轨迹后从跟随器读取生效值。
    Logger.recordOutput("Pathfinding/KpXy", 0.);
    Logger.recordOutput("Pathfinding/KpHeading", 0.);
    recordReadiness(request, ready);

    var limits = model.limits();
    Logger.recordOutput("Pathfinding/SpeedLimit", limits.maxVelocityMPS());
    Logger.recordOutput("Pathfinding/AccelerationLimit", limits.maxAccelerationMPSSq());
    Logger.recordOutput("Pathfinding/OmegaLimit", limits.maxAngularVelocityRadPerSec());
    Logger.recordOutput(
        "Pathfinding/AngularAccelerationLimit", limits.maxAngularAccelerationRadPerSecSq());

    Logger.recordOutput("Pathfinding/StartPose", pose);
    Logger.recordOutput("Pathfinding/ReferenceSpeedMps", 0.);
    Logger.recordOutput("Pathfinding/TargetPose", pose);
    Logger.recordOutput("Pathfinding/Trajectory", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/ErrorMeters", 0.);

    Logger.recordOutput("Pathfinding/WaitSeconds", 0.);
    Logger.recordOutput("Pathfinding/GenerationError", "");

    Logger.recordOutput("Pathfinding/SubmitMs", 0.);
    Logger.recordOutput("Pathfinding/ReceiveMs", 0.);
    Logger.recordOutput("Pathfinding/StepMs", 0.);
    Logger.recordOutput("Pathfinding/ValidateMs", 0.);
    Logger.recordOutput("Pathfinding/GenerateMs", 0.);

    if (fromMenu) {
      resetAuto();
      Logger.recordOutput("Pathfinding/Source", "AUTONOMOUS");
    } else {
      Logger.recordOutput("Pathfinding/Source", "TELEOP");
    }

    recordResult("RUNNING");
  }

  public void recordSubmission(int request) {
    Logger.recordOutput("Pathfinding/SubmitMs", (System.nanoTime() - runStart) / 1e6);
    Logger.recordOutput("Pathfinding/RequestId", request);
    beginStep();
  }

  public void recordWaitingForRoute() {
    clearReferenceSpeed();
    Logger.recordOutput("Pathfinding/Stage", "WAITING");
  }

  public void recordWaitSeconds(double seconds) {
    Logger.recordOutput("Pathfinding/WaitSeconds", seconds);
  }

  public void recordSegment(TrajectorySegment segment) {
    var poses = segment.poses();
    Logger.recordOutput("Pathfinding/Trajectory", poses);

    if (!fromMenu) {
      return;
    }

    Logger.recordOutput("Auto/Trajectory", poses);
    Logger.recordOutput("Auto/Duration", segment.duration());
    Logger.recordOutput("Auto/Gates", goal.lastGateNumber());
  }

  public void recordFeedback(Gains feedback) {
    Logger.recordOutput("Pathfinding/KpXy", feedback.kpXy());
    Logger.recordOutput("Pathfinding/KpHeading", feedback.kpHeading());
  }

  public void recordReference(Step step) {
    var reference = step.reference();
    Logger.recordOutput("Pathfinding/TargetPose", reference.pose());
    Logger.recordOutput("Pathfinding/ReferenceSpeedMps", reference.speed());
    Logger.recordOutput("Pathfinding/ErrorMeters", step.errorMeters());

    if (step.clamped()) {
      Logger.recordOutput("Pathfinding/Stage", "SETTLING");
    } else {
      Logger.recordOutput("Pathfinding/Stage", "FOLLOWING");
    }

    if (!fromMenu) {
      return;
    }

    Logger.recordOutput("Auto/Phase", step.phaseSeconds());
    Logger.recordOutput("Auto/Clamped", step.clamped());
    Logger.recordOutput("Auto/TargetPose", reference.pose());
  }

  public void recordGate(int number) {
    if (fromMenu) {
      Logger.recordOutput("Auto/GateIndex", number);
    }

    if (goal.requiresWaypoints()) {
      Logger.recordOutput("Pathfinding/Passed", number);
    }
  }

  public void clearReferenceSpeed() {
    Logger.recordOutput("Pathfinding/ReferenceSpeedMps", 0.);
  }

  public void recordExit(String result) {
    Logger.recordOutput("Pathfinding/Stage", "EXIT");
    recordResult(result);
    endStep();
  }

  private void recordResult(String result) {
    Logger.recordOutput("Pathfinding/Result", result);

    if (fromMenu) {
      Logger.recordOutput("Auto/Result", result);
    }
  }

  // 只量主线程的同步开销，不把协程挂起的时间计入这一拍。
  public void beginStep() {
    stepStart = System.nanoTime();
  }

  public void endStep() {
    if (stepStart == 0) {
      return;
    }

    Logger.recordOutput("Pathfinding/StepMs", (System.nanoTime() - stepStart) / 1e6);
    stepStart = 0;
  }

  private void recordTask() {
    Logger.recordOutput(
        "Pathfinding/Waypoints",
        goal.points().stream().map(point -> point.pose()).toArray(Pose2d[]::new));
    Logger.recordOutput(
        "Pathfinding/Requirements",
        goal.points().stream().map(Object::toString).toArray(String[]::new));
  }

  private void recordReadiness(int request, boolean ready) {
    Logger.recordOutput("Pathfinding/MapReady", map.ready());
    Logger.recordOutput("Pathfinding/GoalPose", goal.target());
    Logger.recordOutput("Pathfinding/Ready", ready);
    Logger.recordOutput("Pathfinding/RequestId", request);
  }

  private void resetAuto() {
    Logger.recordOutput("Auto/Name", goal.name());
    Logger.recordOutput("Auto/Trajectory", new Pose2d[0]);
    Logger.recordOutput("Auto/Duration", 0.);
    Logger.recordOutput("Auto/Gates", 0);

    Logger.recordOutput("Auto/TargetPose", goal.target());
    Logger.recordOutput("Auto/Phase", 0.);
    Logger.recordOutput("Auto/GateIndex", 0);
    Logger.recordOutput("Auto/Clamped", false);
  }
}
