// 单点交给原生 PathPlannerCommands 寻路、重算和停车。
// 库可能停在附近空格。导航只确认本次落点，机构还要核对原工位。
package frc.robot.commands.drive;

import static frc.robot.pathplanning.PathPlannerBridge.FOLLOWER_TOLERANCE;

import com.pathplanner.lib.commandsv3.PathPlannerCommands;
import com.pathplanner.lib.controllers.MotionResult;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.pathfinding.Pathfinding;
import frc.robot.pathplanning.PathPlannerBridge;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Coroutine;
import org.wpilib.math.geometry.Pose2d;

public final class PathfindToPose extends NavigationCommand {
  private BooleanSupplier manualOverride = () -> false;
  private MotionResult result;

  public PathfindToPose(PathPlannerBridge paths, Pose2d goal, DoubleSupplier clock) {
    super(paths, List.of(goal), clock);
  }

  public PathfindToPose withPathConstraints(PathConstraints requested) {
    checkConfigurable();
    constraints = constraints.min(requested);
    return this;
  }

  public PathfindToPose logAs(String taskName) {
    task = taskName;
    return this;
  }

  public PathfindToPose onlyWhile(BooleanSupplier condition) {
    permitted = condition;
    return this;
  }

  public PathfindToPose withManualOverride(BooleanSupplier override) {
    manualOverride = override;
    return this;
  }

  @Override
  boolean allowed() {
    return !manualOverride.getAsBoolean() && super.allowed();
  }

  @Override
  void navigate(Coroutine cycle, PathPlannerCommands commands) {
    result = null;
    Pathfinding.setPathfinder(paths.grid().pathfinder());
    var motion =
        commands.pathfindToPose(
            poses.getFirst(), constraints, FOLLOWER_TOLERANCE, outcome -> result = outcome);
    awaitMotion(cycle, motion, "Navigate to goal");

    if (manualOverride.getAsBoolean()) {
      exit("MANUAL_OVERRIDE", "DRIVER");
      return;
    }
    if (stopIfStalled() || !reached(result)) {
      return;
    }

    var resolved = result.resolvedGoal().orElseThrow();
    Logger.recordOutput("Pathfinding/ResolvedGoal", new Pose2d[] {resolved});
    awaitStop(cycle, resolved);
  }

  @Override
  public String name() {
    return "PathfindToPose";
  }
}
