// 记录预览、提交、跟随与退出。只使用本拍已经作出的决定，不重新读传感器或采样。
// 菜单任务沿用 Auto 显示，手柄寻路只写 Pathfinding。
package frc.robot.pathplanning.execution;

import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Step;
import frc.robot.pathplanning.input.NavigationGrid;
import frc.robot.pathplanning.input.RouteGoal;
import frc.robot.pathplanning.input.TrajectoryConfig;
import frc.robot.pathplanning.input.TrajectoryConfig.Gains;
import frc.robot.pathplanning.planner.TrajectorySegment;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;

public final class ExecutionLog {
  private final RouteGoal goal;
  private final TrajectoryConfig model;
  private final NavigationGrid map;
  private final boolean fromMenu;
  private boolean previewing;
  private long runStart;
  private long stepStart;
  private boolean timingStep;

  public ExecutionLog(
      RouteGoal goal, TrajectoryConfig model, NavigationGrid map, boolean fromMenu) {
    this.goal = goal;
    this.model = model;
    this.map = map;
    this.fromMenu = fromMenu;
  }

  public void recordPreview(
      Pose2d pose, int request, Optional<Alliance> side, String reason, boolean ready) {
    if (!previewing) {
      recordTask();
      Logger.recordOutput("Pathfinding/Trajectory", new Pose2d[0]);
      Logger.recordOutput("Pathfinding/TargetPose", goal.target());
    }

    previewing = true;
    Logger.recordOutput("Pathfinding/Stage", "PREVIEW");
    Logger.recordOutput("Pathfinding/PreviewPose", pose);
    recordReadiness(request, reason, ready);

    if (fromMenu) {
      resetAuto(side);
    }
  }

  public void clearPreview() {
    if (!previewing) {
      return;
    }

    previewing = false;
    Logger.recordOutput("Pathfinding/Stage", "INACTIVE");
    Logger.recordOutput("Pathfinding/Ready", false);
    Logger.recordOutput("Pathfinding/ReadyReason", "");
    Logger.recordOutput("Pathfinding/TargetPose", Pose2d.ZERO);

    if (!fromMenu) {
      return;
    }

    Logger.recordOutput("Auto/Name", "");
    Logger.recordOutput("Auto/TargetPose", Pose2d.ZERO);
  }

  public void beginRun(String modeName) {
    runStart = System.nanoTime();
    timingStep = false;
    previewing = false;
    recordTask();
    Logger.recordOutput("Pathfinding/Passed", 0);
    Logger.recordOutput("Pathfinding/ActionGate", 0);
    Logger.recordOutput("Pathfinding/Interval", 0);

    // 先清掉上一趟的增益。等跟随器给出第一帧参考，recordReference 才写入实际使用值。
    Logger.recordOutput("Pathfinding/KpXy", 0.);
    Logger.recordOutput("Pathfinding/KpHeading", 0.);
    String source = "TELEOP";

    if (fromMenu) {
      source = modeName;
    }

    Logger.recordOutput("Pathfinding/Source", source);
  }

  public void recordStart(
      Pose2d pose, int request, Optional<Alliance> side, String reason, boolean ready) {
    recordReadiness(request, reason, ready);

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
    Logger.recordOutput("Pathfinding/RejectReason", "");
    Logger.recordOutput("Pathfinding/GenerationError", "");

    Logger.recordOutput("Pathfinding/SubmitMs", 0.);
    Logger.recordOutput("Pathfinding/ReceiveMs", 0.);
    Logger.recordOutput("Pathfinding/StepMs", 0.);
    Logger.recordOutput("Pathfinding/ValidateMs", 0.);
    Logger.recordOutput("Pathfinding/GenerateMs", 0.);

    if (fromMenu) {
      resetAuto(side);
    }

    recordResult("RUNNING", "NONE");
  }

  public void recordSubmission(int request) {
    Logger.recordOutput("Pathfinding/SubmitMs", (System.nanoTime() - runStart) / 1e6);
    Logger.recordOutput("Pathfinding/RequestId", request);
  }

  public void recordWaitingForRoute() {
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

  public void recordReference(Step step, Gains feedback) {
    Logger.recordOutput("Pathfinding/KpXy", feedback.kpXy());
    Logger.recordOutput("Pathfinding/KpHeading", feedback.kpHeading());
    var reference = step.reference();
    Logger.recordOutput("Pathfinding/TargetPose", reference.pose());
    Logger.recordOutput("Pathfinding/ReferenceSpeedMps", reference.speed());
    Logger.recordOutput("Pathfinding/ErrorMeters", step.errorMeters());

    if (!fromMenu) {
      return;
    }

    Logger.recordOutput("Auto/Phase", step.phaseSeconds());
    Logger.recordOutput("Auto/GateIndex", step.gateNumber());
    Logger.recordOutput("Auto/Clamped", step.clamped());
    Logger.recordOutput("Auto/Status", step.status().name());
    Logger.recordOutput("Auto/TargetPose", reference.pose());
  }

  public void recordFollowing(boolean clamped) {
    String stage = "FOLLOWING";

    if (clamped) {
      stage = "SETTLING";
    }

    Logger.recordOutput("Pathfinding/Stage", stage);
  }

  public void recordGate(int number, boolean hasAction) {
    Logger.recordOutput("Pathfinding/Passed", number);

    if (hasAction) {
      Logger.recordOutput("Pathfinding/ActionGate", number);
    }
  }

  public void recordWaitingForAction() {
    Logger.recordOutput("Pathfinding/Stage", "WAITING_ACTION");
  }

  public void clearReferenceSpeed() {
    Logger.recordOutput("Pathfinding/ReferenceSpeedMps", 0.);
  }

  public void recordExit(String result, String reason) {
    Logger.recordOutput("Pathfinding/Stage", "EXIT");
    recordResult(result, reason);
    endStep();
  }

  private void recordResult(String result, String reason) {
    Logger.recordOutput("Pathfinding/Result", result);
    Logger.recordOutput("Pathfinding/Reason", reason);

    if (fromMenu) {
      Logger.recordOutput("Auto/Result", result);
      Logger.recordOutput("Auto/Reason", reason);
    }
  }

  // 只量主线程的同步开销，不把协程挂起的时间计入这一拍。
  public void beginStep() {
    stepStart = System.nanoTime();
    timingStep = true;
  }

  public void endStep() {
    if (!timingStep) {
      return;
    }

    timingStep = false;
    Logger.recordOutput("Pathfinding/StepMs", (System.nanoTime() - stepStart) / 1e6);
  }

  private void recordTask() {
    Logger.recordOutput(
        "Pathfinding/Waypoints",
        goal.points().stream().map(point -> point.pose()).toArray(Pose2d[]::new));
    Logger.recordOutput(
        "Pathfinding/Requirements",
        goal.points().stream().map(Object::toString).toArray(String[]::new));
  }

  private void recordReadiness(int request, String reason, boolean ready) {
    Logger.recordOutput("Pathfinding/MapReady", map.ready());
    Logger.recordOutput("Pathfinding/GoalPose", goal.target());
    Logger.recordOutput("Pathfinding/Ready", ready);
    Logger.recordOutput("Pathfinding/ReadyReason", reason);
    Logger.recordOutput("Pathfinding/RequestId", request);
  }

  private void resetAuto(Optional<Alliance> side) {
    Logger.recordOutput("Auto/Name", goal.name());
    Logger.recordOutput("Auto/Trajectory", new Pose2d[0]);
    Logger.recordOutput("Auto/TrajectoryName", "");
    Logger.recordOutput("Auto/Duration", 0.);
    Logger.recordOutput("Auto/Gates", 0);

    Logger.recordOutput("Auto/PreviewRejected", "");
    Logger.recordOutput("Auto/PreviewReason", "");
    Logger.recordOutput("Auto/RedRejected", side.orElse(null) == Alliance.RED);

    Logger.recordOutput("Auto/TargetPose", goal.target());
    Logger.recordOutput("Auto/Phase", 0.);
    Logger.recordOutput("Auto/GateIndex", 0);
    Logger.recordOutput("Auto/Clamped", false);
    Logger.recordOutput("Auto/Status", "");

    Logger.recordOutput("Auto/SpeedLimit", model.limits().maxVelocityMPS());
    Logger.recordOutput("Auto/AccelerationLimit", model.limits().maxAccelerationMPSSq());
  }
}
