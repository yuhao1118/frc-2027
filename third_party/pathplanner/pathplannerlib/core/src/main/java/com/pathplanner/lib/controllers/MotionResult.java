package com.pathplanner.lib.controllers;

import java.util.Objects;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;

/**
 * Outcome of one pathfinding run. For a pathfinding approach followed by an authored path, the
 * status covers the whole run and the poses describe the approach in field coordinates.
 *
 * @param status How the run ended
 * @param requestedGoal Last requested target, including any alliance flip of an authored path
 * @param resolvedGoal Last planned endpoint, which may differ from a blocked goal. Empty if no
 *     endpoint was determined. Its presence alone does not imply arrival.
 */
public record MotionResult(Status status, Pose2d requestedGoal, Optional<Pose2d> resolvedGoal) {
  public MotionResult {
    Objects.requireNonNull(status);
    Objects.requireNonNull(requestedGoal);
    Objects.requireNonNull(resolvedGoal);
  }

  /** Terminal states of a pathfinding run. */
  public enum Status {
    /** Reached the resolved goal and finished any authored continuation. */
    REACHED,
    /** The initial search or a replan could not find a route. */
    NO_ROUTE,
    /** The motion was stopped before it finished. */
    INTERRUPTED
  }
}
