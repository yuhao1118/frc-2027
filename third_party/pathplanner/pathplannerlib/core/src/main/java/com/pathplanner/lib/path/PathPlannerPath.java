package com.pathplanner.lib.path;

import static com.pathplanner.lib.path.GraphJson.*;
import static org.wpilib.units.Units.*;

import com.google.gson.JsonObject;
import java.io.IOException;
import java.nio.file.Path;
import java.util.*;
import java.util.stream.Collectors;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Filesystem;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

/**
 * A swerve path authored in the GUI or constructed directly from waypoints and directed branches.
 * Paths loaded from GUI files allow automatic alliance flipping. Paths built in code use absolute
 * field coordinates unless you opt in with {@link #withAllianceFlipping(boolean)}.
 */
public final class PathPlannerPath
    extends Graph<PathPlannerPath.PathNode, PathPlannerPath.PathBranch> {
  public record EndTolerance(double distanceMeters, double angleRadians) {
    public static final EndTolerance DEFAULT = new EndTolerance(0.1, Math.toRadians(2));

    public EndTolerance {
      nonnegative(distanceMeters, "distance tolerance");
      nonnegative(angleRadians, "angle tolerance");
    }

    /** Sets the allowed position and heading errors at a terminal waypoint. */
    public EndTolerance(Distance distance, Angle angle) {
      this(distance.in(Meters), angle.in(Radians));
    }
  }

  public record PathNode(String id, Waypoint waypoint, EndTolerance endTolerance)
      implements Graph.Vertex {
    public PathNode {
      Objects.requireNonNull(waypoint);
      Objects.requireNonNull(endTolerance);
    }

    private static PathNode create(
        Waypoint.Type type,
        double x,
        double y,
        Rotation2d rotation,
        Translation2d target,
        boolean unprofiled) {
      var waypoint =
          new Waypoint(
              type,
              new Translation2d(x, y),
              rotation,
              target,
              unprofiled,
              new PathConstraints(3, Math.toRadians(540), Math.toRadians(720)),
              List.of());
      return new PathNode(UUID.randomUUID().toString(), waypoint, EndTolerance.DEFAULT);
    }

    public static PathNode translation(double x, double y) {
      return create(Waypoint.Type.TRANSLATION, x, y, Rotation2d.ZERO, null, false);
    }

    /** Targets the field position while holding the robot's heading. */
    public static PathNode translation(Distance x, Distance y) {
      return translation(x.in(Meters), y.in(Meters));
    }

    public static PathNode pose(double x, double y, Rotation2d heading) {
      return create(Waypoint.Type.POSE, x, y, heading, null, false);
    }

    /** Targets a field position and heading. */
    public static PathNode pose(Distance x, Distance y, Rotation2d heading) {
      return pose(x.in(Meters), y.in(Meters), heading);
    }

    public static PathNode pointTowards(double x, double y, Translation2d target) {
      return pointTowards(x, y, target, Rotation2d.ZERO, false);
    }

    /** Faces the target while driving to the field position. */
    public static PathNode pointTowards(Distance x, Distance y, Translation2d target) {
      return pointTowards(x.in(Meters), y.in(Meters), target);
    }

    public static PathNode pointTowards(
        double x, double y, Translation2d target, Rotation2d offset, boolean unprofiled) {
      return create(Waypoint.Type.POINT_TOWARDS, x, y, offset, target, unprofiled);
    }

    /** Faces the target with a rotation offset and optional direct rotation feedback. */
    public static PathNode pointTowards(
        Distance x, Distance y, Translation2d target, Rotation2d offset, boolean unprofiled) {
      return pointTowards(x.in(Meters), y.in(Meters), target, offset, unprofiled);
    }

    /** Sets the linear speed limit while targeting this waypoint. */
    public PathNode withMaxVelocity(LinearVelocity velocity) {
      return withMaxVelocity(velocity.in(MetersPerSecond));
    }

    public PathNode withMaxVelocity(double metersPerSecond) {
      var constraints = waypoint.constraints();
      return withConstraints(
          new PathConstraints(
              metersPerSecond,
              constraints.maxAngularVelocityRadPerSec(),
              constraints.maxAngularAccelerationRadPerSecSq()));
    }

    /** Sets the limits that apply while this waypoint is targeted. */
    public PathNode withConstraints(PathConstraints constraints) {
      return new PathNode(
          id,
          new Waypoint(
              waypoint.type(),
              waypoint.position(),
              waypoint.rotation(),
              waypoint.targetPosition(),
              waypoint.unprofiled(),
              constraints,
              waypoint.events()),
          endTolerance);
    }

    /** Holds the named event true while this waypoint is the active target. */
    public PathNode withEventOnTarget(String name) {
      var events = new ArrayList<>(waypoint.events());
      events.add(name);
      return new PathNode(
          id,
          new Waypoint(
              waypoint.type(),
              waypoint.position(),
              waypoint.rotation(),
              waypoint.targetPosition(),
              waypoint.unprofiled(),
              waypoint.constraints(),
              events),
          endTolerance);
    }

    public PathNode withEndTolerance(double meters, Rotation2d angle) {
      return new PathNode(id, waypoint, new EndTolerance(meters, angle.getRadians()));
    }

    /** Sets the final position tolerance and the heading tolerance as a rotation. */
    public PathNode withEndTolerance(Distance distance, Rotation2d angle) {
      return withEndTolerance(distance.in(Meters), angle);
    }

    /** Sets the position and heading tolerances when this waypoint ends a path. */
    public PathNode withEndTolerance(Distance distance, Angle angle) {
      return new PathNode(id, waypoint, new EndTolerance(distance, angle));
    }
  }

  public sealed interface Transition permits DistanceTransition, ConditionTransition {}

  /**
   * Hand off when within this radius or past its threshold along the incoming segment. Valid
   * distances below 0.10 m use 0.10 m for both approach braking and the handoff.
   */
  public record DistanceTransition(double meters) implements Transition {
    public DistanceTransition {
      meters = Math.max(0.1, nonnegative(meters, "handoff distance"));
    }

    /** Creates a handoff with the same 0.10 m minimum as a distance in meters. */
    public DistanceTransition(Distance distance) {
      this(distance.in(Meters));
    }
  }

  public record ConditionTransition(String name) implements Transition {
    public ConditionTransition {
      GraphJson.name(name, "condition");
    }
  }

  public record BranchEvent(String name, double position) {
    public BranchEvent {
      GraphJson.name(name, "branch event");
      nonnegative(position, "branch event position");
      if (position > 1) throw new IllegalArgumentException("Branch event position exceeds 1");
    }
  }

  public record PathBranch(
      String id, String sourceId, String targetId, Transition transition, List<BranchEvent> events)
      implements Graph.Edge {
    public PathBranch {
      Objects.requireNonNull(transition);
      events = List.copyOf(events);
    }

    /** Starts a separate route at a named waypoint of the graph. */
    public static BranchStart from(PathNode source) {
      return new BranchStart(source);
    }
  }

  public record BranchStart(PathNode source) {
    public PathBuilder to(PathNode target) {
      return startAt(source).withWaypoint(target);
    }
  }

  /** Starts a path in absolute, field-centered coordinates. Alliance flipping is off by default. */
  public static PathBuilder startAt(PathNode root) {
    return new PathBuilder(root);
  }

  private final Map<String, Double> distancesToEnd = new HashMap<>();
  private final boolean allowAllianceFlipping;

  /** Builds a graph in absolute field coordinates. */
  public PathPlannerPath(List<PathNode> nodes, List<PathBranch> branches) {
    this(nodes, branches, false);
  }

  PathPlannerPath(List<PathNode> nodes, List<PathBranch> branches, boolean allowAllianceFlipping) {
    super(nodes, branches, false);
    this.allowAllianceFlipping = allowAllianceFlipping;
    for (PathNode node : topologicalOrder.reversed()) {
      var edges = outgoing(node.id());
      double shortest = edges.isEmpty() ? 0 : Double.POSITIVE_INFINITY;
      for (PathBranch edge : edges) {
        var next = node(edge.targetId());
        double length = node.waypoint().position().getDistance(next.waypoint().position());
        shortest = Math.min(shortest, length + distancesToEnd.get(next.id()));
      }
      distancesToEnd.put(node.id(), shortest);
    }
  }

  /** Shortest distance in meters along directed branches from this waypoint to any leaf. */
  public double distanceToEnd(String nodeId) {
    return distancesToEnd.get(nodeId);
  }

  /** Build a simple path with the default 0.25 m handoff and GUI endpoint tolerances. */
  public static PathPlannerPath fromWaypoints(List<Waypoint> waypoints) {
    return fromWaypoints(waypoints, EndTolerance.DEFAULT);
  }

  /** Build a simple path with the default 0.25 m handoff and a custom final tolerance. */
  public static PathPlannerPath fromWaypoints(List<Waypoint> waypoints, EndTolerance tolerance) {
    return fromWaypoints(waypoints, new DistanceTransition(0.25), tolerance);
  }

  /** Build a linear graph with a specified distance handoff at each intermediate waypoint. */
  public static PathPlannerPath fromWaypoints(
      List<Waypoint> waypoints, DistanceTransition handoff) {
    return fromWaypoints(waypoints, handoff, EndTolerance.DEFAULT);
  }

  /** Build a linear graph with independent intermediate handoffs and final pose tolerance. */
  public static PathPlannerPath fromWaypoints(
      List<Waypoint> waypoints, DistanceTransition handoff, EndTolerance tolerance) {
    var nodes = new ArrayList<PathNode>(waypoints.size());
    var edges = new ArrayList<PathBranch>(Math.max(0, waypoints.size() - 1));
    for (int i = 0; i < waypoints.size(); i++) {
      String id = "node-" + i;
      if (i > 0) {
        edges.add(new PathBranch("branch-" + i, nodes.get(i - 1).id(), id, handoff, List.of()));
      }
      var endTolerance = i == waypoints.size() - 1 ? tolerance : EndTolerance.DEFAULT;
      nodes.add(new PathNode(id, waypoints.get(i), endTolerance));
    }
    return new PathPlannerPath(nodes, edges);
  }

  /** Whether the drivetrain's alliance flip can be applied to this path. */
  public boolean allowsAllianceFlipping() {
    return allowAllianceFlipping;
  }

  /**
   * Returns a path with automatic alliance flipping enabled or disabled. Enabling it leaves the
   * coordinates unchanged until the drivetrain requests a flip at the start of a run.
   */
  public PathPlannerPath withAllianceFlipping(boolean enabled) {
    return enabled == allowAllianceFlipping
        ? this
        : new PathPlannerPath(nodes(), branches(), enabled);
  }

  /** Copy this path with the given pose tolerance at every terminal waypoint. */
  public PathPlannerPath withEndTolerance(EndTolerance tolerance) {
    Objects.requireNonNull(tolerance);
    var updated = new ArrayList<PathNode>(nodes().size());
    for (var node : nodes()) {
      updated.add(
          outgoing(node.id()).isEmpty()
              ? new PathNode(node.id(), node.waypoint(), tolerance)
              : node);
    }
    return new PathPlannerPath(updated, branches(), allowAllianceFlipping);
  }

  public static PathPlannerPath fromPathFile(String name) throws IOException {
    return fromFile(
        Filesystem.getDeployDirectory()
            .toPath()
            .resolve("pathplanner/paths")
            .resolve(deployName(name) + ".path"));
  }

  public static PathPlannerPath fromFile(Path file) throws IOException {
    return GraphJson.read(file, PathPlannerPath::fromJson);
  }

  public static PathPlannerPath fromJson(JsonObject file) {
    checkVersion(file);
    var nodes = new ArrayList<PathNode>();
    for (var item : array(file, "nodes")) {
      var node = object(item, "node");
      var tolerance = object(node.get("endTolerance"), "endTolerance");
      nodes.add(
          new PathNode(
              string(node, "id"),
              Waypoint.fromJson(object(node.get("waypoint"), "waypoint")),
              new EndTolerance(
                  number(tolerance, "distanceMeters"),
                  Math.toRadians(number(tolerance, "angleDegrees")))));
    }
    var branches = new ArrayList<PathBranch>();
    for (var item : array(file, "branches")) {
      var branch = object(item, "branch");
      var transition = object(branch.get("transition"), "transition");
      Transition handoff =
          switch (string(transition, "type")) {
            case "distance" -> new DistanceTransition(number(transition, "distanceMeters"));
            case "condition" -> new ConditionTransition(string(transition, "conditionName"));
            default ->
                throw new IllegalArgumentException(
                    "Unknown path transition " + transition.get("type"));
          };
      var events = new ArrayList<BranchEvent>();
      if (!absent(branch, "events")) {
        for (var assignment : array(branch, "events")) {
          var event = object(assignment, "branch event");
          events.add(new BranchEvent(string(event, "name"), number(event, "position")));
        }
      }
      branches.add(
          new PathBranch(
              string(branch, "id"),
              string(branch, "sourceId"),
              string(branch, "targetId"),
              handoff,
              events));
    }
    return new PathPlannerPath(nodes, branches, true);
  }

  public Set<String> conditionNames() {
    return branches().stream()
        .map(PathBranch::transition)
        .filter(ConditionTransition.class::isInstance)
        .map(ConditionTransition.class::cast)
        .map(ConditionTransition::name)
        .collect(Collectors.toUnmodifiableSet());
  }

  public Pose2d getStartingPose() {
    var waypoint = root().waypoint();
    return new Pose2d(
        waypoint.position(), waypoint.headingAt(waypoint.position(), Rotation2d.ZERO));
  }

  /** Flips the coordinates explicitly and preserves the automatic alliance flipping setting. */
  public PathPlannerPath flipPath() {
    return new PathPlannerPath(
        nodes().stream()
            .map(n -> new PathNode(n.id(), n.waypoint().flipped(), n.endTolerance()))
            .toList(),
        branches(),
        allowAllianceFlipping);
  }
}
