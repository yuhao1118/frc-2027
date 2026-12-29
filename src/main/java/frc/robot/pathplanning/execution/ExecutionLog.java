// 菜单和手柄共用一套寻路记录。Name 标识目标，Source 区分启动入口。
// 只使用本拍已经作出的决定，不重新读传感器或采样。
package frc.robot.pathplanning.execution;

import frc.robot.pathplanning.follower.GatedTrajectoryFollower.Step;
import frc.robot.pathplanning.input.ChoreoWaypoints.Point;
import java.util.List;
import java.util.Objects;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;

public final class ExecutionLog {
  public enum Source {
    AUTONOMOUS,
    TELEOP
  }

  private String name;
  private String source = "";
  private final Pose2d target;
  private final Pose2d[] waypoints;
  private boolean previewing;
  private boolean requested;

  public ExecutionLog(String name, Pose2d target, List<Point> points) {
    this.name = name;
    this.target = target;
    waypoints = points.stream().map(Point::pose).toArray(Pose2d[]::new);
  }

  public void setTask(String taskName, Source source) {
    if (requested) {
      throw new IllegalStateException("Navigation already started");
    }

    Objects.requireNonNull(taskName);
    Objects.requireNonNull(source);
    name = taskName;
    this.source = source.name();

    if (previewing) {
      recordTask();
    }
  }

  public void recordPreview() {
    if (previewing) {
      return;
    }

    recordTask();
    Logger.recordOutput("Pathfinding/TargetPose", target);
    Logger.recordOutput("Pathfinding/Stage", "PREVIEW");
    Logger.recordOutput("Pathfinding/Result", "");
    previewing = true;
  }

  public void clearPreview() {
    if (!previewing) {
      return;
    }

    previewing = false;
    Logger.recordOutput("Pathfinding/Stage", "INACTIVE");
    Logger.recordOutput("Pathfinding/Name", "");
    Logger.recordOutput("Pathfinding/GoalPose", Pose2d.ZERO);
    Logger.recordOutput("Pathfinding/TargetPose", Pose2d.ZERO);
    Logger.recordOutput("Pathfinding/Waypoints", new Pose2d[0]);
  }

  public void recordRequest() {
    requested = true;
    previewing = false;
    recordTask();
  }

  public static void recordReady(boolean ready) {
    Logger.recordOutput("Pathfinding/Ready", ready);
    if (!ready) {
      recordExit("FAULT");
      return;
    }

    Logger.recordOutput("Pathfinding/Result", "RUNNING");
  }

  // 切换目标或重新发车时，上一趟的参考不再有效。
  private void recordTask() {
    Logger.recordOutput("Pathfinding/Name", name);
    Logger.recordOutput("Pathfinding/Source", source);
    Logger.recordOutput("Pathfinding/GoalPose", target);
    Logger.recordOutput("Pathfinding/Waypoints", waypoints);
    Logger.recordOutput("Pathfinding/Trajectory", new Pose2d[0]);
    Logger.recordOutput("Pathfinding/Passed", 0);
    Logger.recordOutput("Pathfinding/Phase", 0.);
    Logger.recordOutput("Pathfinding/ErrorMeters", 0.);
    Logger.recordOutput("Pathfinding/GenerationError", "");
  }

  public static void recordPlanning(Pose2d start) {
    Logger.recordOutput("Pathfinding/TargetPose", start);
    Logger.recordOutput("Pathfinding/Stage", "WAITING");
  }

  public static void recordReference(Step step) {
    Logger.recordOutput("Pathfinding/Phase", step.phaseSeconds());
    Logger.recordOutput("Pathfinding/TargetPose", step.reference().pose);
    Logger.recordOutput("Pathfinding/ErrorMeters", step.errorMeters());
    String stage = step.clamped() ? "SETTLING" : "FOLLOWING";
    Logger.recordOutput("Pathfinding/Stage", stage);
  }

  public static void recordExit(String result) {
    Logger.recordOutput("Pathfinding/Stage", "EXIT");
    Logger.recordOutput("Pathfinding/Result", result);
  }
}
