package com.pathplanner.lib.config;

import static org.wpilib.units.Units.*;

import com.pathplanner.lib.controllers.MotionResult;
import com.pathplanner.lib.controllers.PathEvents;
import com.pathplanner.lib.controllers.PathFollower;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.FlippingUtil;
import com.pathplanner.lib.util.PPLibTelemetry;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import com.pathplanner.lib.util.swerve.SwerveSetpointGenerator;
import java.util.Objects;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Predicate;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Time;

/** Measured swerve state and setpoint output shared by both command builders. */
public final class SwerveDriveConfig {
  public static final double DEFAULT_LOOP_PERIOD_SECONDS = 0.020;

  /** Time between successive drive updates, in seconds. */
  public final double loopPeriodSeconds;

  /** Feedback gains used for every path followed by this drivetrain. */
  public final PathFollowerGains followerGains;

  private final Supplier<Pose2d> pose;
  private final Consumer<Pose2d> resetPose;
  private final Supplier<ChassisVelocities> speeds;
  private final Supplier<SwerveModuleVelocity[]> moduleVelocities;
  private final Consumer<SwerveSetpoint> output;
  private final BooleanSupplier flip;
  private final SwerveSetpointGenerator generator;
  private final double maxBrakingAcceleration;
  private final ModuleConfig moduleConfig;
  private final double maxSteerRadiansPerSecond;

  /**
   * Starts a drivetrain configuration, typically with {@link RobotConfig#fromGUISettings()}. Supply
   * odometry, robot-relative speeds, measured module velocities and setpoint output before
   * building.
   */
  public static Builder builder(RobotConfig config) {
    return new Builder(config);
  }

  /** Configures the callbacks and limits for a four-module swerve drivetrain. */
  public static final class Builder {
    private final RobotConfig config;
    private Supplier<Pose2d> pose;
    private Consumer<Pose2d> resetPose;
    private Supplier<ChassisVelocities> speeds;
    private Supplier<SwerveModuleVelocity[]> moduleVelocities;
    private Consumer<SwerveSetpoint> output;
    private BooleanSupplier flip = () -> false;
    private double maxSteerRadiansPerSecond = RotationsPerSecond.of(10).in(RadiansPerSecond);
    private double loopPeriodSeconds = DEFAULT_LOOP_PERIOD_SECONDS;
    private PathFollowerGains followerGains = PathFollowerGains.DEFAULT;

    private Builder(RobotConfig config) {
      this.config = Objects.requireNonNull(config, "config");
    }

    /** Reads and resets the robot pose in field-centered coordinates. */
    public Builder odometry(Supplier<Pose2d> pose, Consumer<Pose2d> resetPose) {
      this.pose = Objects.requireNonNull(pose, "pose");
      this.resetPose = Objects.requireNonNull(resetPose, "resetPose");
      return this;
    }

    /** Supplies the measured chassis velocities in the robot frame. */
    public Builder robotRelativeSpeeds(Supplier<ChassisVelocities> speeds) {
      this.speeds = Objects.requireNonNull(speeds, "robotRelativeSpeeds");
      return this;
    }

    /** Supplies measured module velocities and angles in FL, FR, BL, BR order. */
    public Builder moduleVelocities(Supplier<SwerveModuleVelocity[]> moduleVelocities) {
      this.moduleVelocities = Objects.requireNonNull(moduleVelocities, "moduleVelocities");
      return this;
    }

    /** Applies the requested module states and feedforwards in FL, FR, BL, BR order. */
    public Builder output(Consumer<SwerveSetpoint> output) {
      this.output = Objects.requireNonNull(output, "output");
      return this;
    }

    /** Sets the module steering speed limit. Defaults to 10 rotations per second. */
    public Builder maxSteerVelocity(AngularVelocity velocity) {
      return maxSteerVelocity(velocity.in(RadiansPerSecond));
    }

    /** Sets the module steering speed limit in radians per second. */
    public Builder maxSteerVelocity(double radiansPerSecond) {
      if (!(radiansPerSecond > 0) || !Double.isFinite(radiansPerSecond)) {
        throw new IllegalArgumentException("Maximum steering velocity must be finite and positive");
      }
      maxSteerRadiansPerSecond = radiansPerSecond;
      return this;
    }

    /**
     * Determines whether to flip eligible paths and auto starting poses at run start. Defaults to
     * false. Paths built in code must opt in to alliance flipping.
     */
    public Builder shouldFlip(BooleanSupplier flip) {
      this.flip = Objects.requireNonNull(flip, "shouldFlip");
      return this;
    }

    /** Sets the interval between drive updates. Defaults to 20 ms. */
    public Builder loopPeriod(Time period) {
      return loopPeriod(period.in(Seconds));
    }

    /** Sets the interval between drive updates in seconds. */
    public Builder loopPeriod(double seconds) {
      loopPeriodSeconds = seconds;
      return this;
    }

    /** Sets the path feedback gains. Defaults to {@link PathFollowerGains#DEFAULT}. */
    public Builder followerGains(PathFollowerGains gains) {
      followerGains = Objects.requireNonNull(gains, "followerGains");
      return this;
    }

    /** Creates an independent configuration without sampling any drivetrain callbacks. */
    public SwerveDriveConfig build() {
      if (pose == null) throw new IllegalStateException("Missing odometry");
      if (speeds == null) throw new IllegalStateException("Missing robotRelativeSpeeds");
      if (moduleVelocities == null) throw new IllegalStateException("Missing moduleVelocities");
      if (output == null) throw new IllegalStateException("Missing output");
      return new SwerveDriveConfig(
          config,
          maxSteerRadiansPerSecond,
          pose,
          resetPose,
          speeds,
          moduleVelocities,
          output,
          flip,
          followerGains,
          loopPeriodSeconds);
    }
  }

  /** Configures a drivetrain with a measured steering limit and the default 20 ms loop. */
  public SwerveDriveConfig(
      RobotConfig config,
      AngularVelocity maxSteerVelocity,
      Supplier<Pose2d> pose,
      Consumer<Pose2d> resetPose,
      Supplier<ChassisVelocities> speeds,
      Supplier<SwerveModuleVelocity[]> moduleVelocities,
      Consumer<SwerveSetpoint> output,
      BooleanSupplier flip) {
    this(
        config,
        maxSteerVelocity.in(RadiansPerSecond),
        pose,
        resetPose,
        speeds,
        moduleVelocities,
        output,
        flip);
  }

  /** Configures a drivetrain with a steering limit and control period in WPILib units. */
  public SwerveDriveConfig(
      RobotConfig config,
      AngularVelocity maxSteerVelocity,
      Supplier<Pose2d> pose,
      Consumer<Pose2d> resetPose,
      Supplier<ChassisVelocities> speeds,
      Supplier<SwerveModuleVelocity[]> moduleVelocities,
      Consumer<SwerveSetpoint> output,
      BooleanSupplier flip,
      Time loopPeriod) {
    this(
        config,
        maxSteerVelocity.in(RadiansPerSecond),
        pose,
        resetPose,
        speeds,
        moduleVelocities,
        output,
        flip,
        loopPeriod.in(Seconds));
  }

  /** Configures a steering limit and custom path feedback for the default 20 ms loop. */
  public SwerveDriveConfig(
      RobotConfig config,
      AngularVelocity maxSteerVelocity,
      Supplier<Pose2d> pose,
      Consumer<Pose2d> resetPose,
      Supplier<ChassisVelocities> speeds,
      Supplier<SwerveModuleVelocity[]> moduleVelocities,
      Consumer<SwerveSetpoint> output,
      BooleanSupplier flip,
      PathFollowerGains followerGains) {
    this(
        config,
        maxSteerVelocity.in(RadiansPerSecond),
        pose,
        resetPose,
        speeds,
        moduleVelocities,
        output,
        flip,
        followerGains);
  }

  /** Configures custom path feedback, steering limit and interval between drive updates. */
  public SwerveDriveConfig(
      RobotConfig config,
      AngularVelocity maxSteerVelocity,
      Supplier<Pose2d> pose,
      Consumer<Pose2d> resetPose,
      Supplier<ChassisVelocities> speeds,
      Supplier<SwerveModuleVelocity[]> moduleVelocities,
      Consumer<SwerveSetpoint> output,
      BooleanSupplier flip,
      PathFollowerGains followerGains,
      Time loopPeriod) {
    this(
        config,
        maxSteerVelocity.in(RadiansPerSecond),
        pose,
        resetPose,
        speeds,
        moduleVelocities,
        output,
        flip,
        followerGains,
        loopPeriod.in(Seconds));
  }

  /** Configures a four-module drivetrain. Module order is FL, FR, BL, BR. */
  public SwerveDriveConfig(
      RobotConfig config,
      double maxSteerRadiansPerSecond,
      Supplier<Pose2d> pose,
      Consumer<Pose2d> resetPose,
      Supplier<ChassisVelocities> speeds,
      Supplier<SwerveModuleVelocity[]> moduleVelocities,
      Consumer<SwerveSetpoint> output,
      BooleanSupplier flip) {
    this(
        config,
        maxSteerRadiansPerSecond,
        pose,
        resetPose,
        speeds,
        moduleVelocities,
        output,
        flip,
        DEFAULT_LOOP_PERIOD_SECONDS);
  }

  /** Configures a drivetrain for a scheduler that runs once per loopPeriodSeconds. */
  public SwerveDriveConfig(
      RobotConfig config,
      double maxSteerRadiansPerSecond,
      Supplier<Pose2d> pose,
      Consumer<Pose2d> resetPose,
      Supplier<ChassisVelocities> speeds,
      Supplier<SwerveModuleVelocity[]> moduleVelocities,
      Consumer<SwerveSetpoint> output,
      BooleanSupplier flip,
      double loopPeriodSeconds) {
    this(
        config,
        maxSteerRadiansPerSecond,
        pose,
        resetPose,
        speeds,
        moduleVelocities,
        output,
        flip,
        PathFollowerGains.DEFAULT,
        loopPeriodSeconds);
  }

  /** Configures custom path feedback for the default 20 ms loop. */
  public SwerveDriveConfig(
      RobotConfig config,
      double maxSteerRadiansPerSecond,
      Supplier<Pose2d> pose,
      Consumer<Pose2d> resetPose,
      Supplier<ChassisVelocities> speeds,
      Supplier<SwerveModuleVelocity[]> moduleVelocities,
      Consumer<SwerveSetpoint> output,
      BooleanSupplier flip,
      PathFollowerGains followerGains) {
    this(
        config,
        maxSteerRadiansPerSecond,
        pose,
        resetPose,
        speeds,
        moduleVelocities,
        output,
        flip,
        followerGains,
        DEFAULT_LOOP_PERIOD_SECONDS);
  }

  /** Configures custom path feedback and the interval between drive updates in seconds. */
  public SwerveDriveConfig(
      RobotConfig config,
      double maxSteerRadiansPerSecond,
      Supplier<Pose2d> pose,
      Consumer<Pose2d> resetPose,
      Supplier<ChassisVelocities> speeds,
      Supplier<SwerveModuleVelocity[]> moduleVelocities,
      Consumer<SwerveSetpoint> output,
      BooleanSupplier flip,
      PathFollowerGains followerGains,
      double loopPeriodSeconds) {
    if (!(loopPeriodSeconds > 0) || !Double.isFinite(loopPeriodSeconds))
      throw new IllegalArgumentException("Loop period must be finite and positive");
    this.followerGains = Objects.requireNonNull(followerGains);
    this.loopPeriodSeconds = loopPeriodSeconds;
    this.pose = Objects.requireNonNull(pose);
    this.resetPose = Objects.requireNonNull(resetPose);
    this.speeds = Objects.requireNonNull(speeds);
    this.moduleVelocities = Objects.requireNonNull(moduleVelocities);
    this.output = Objects.requireNonNull(output);
    this.flip = Objects.requireNonNull(flip);
    this.maxBrakingAcceleration = config.maxBrakingAcceleration();
    this.moduleConfig = config.moduleConfig;
    this.maxSteerRadiansPerSecond = maxSteerRadiansPerSecond;
    this.generator = new SwerveSetpointGenerator(config, maxSteerRadiansPerSecond);
  }

  /** Samples the alliance transformation once at the start of a run. */
  public boolean shouldFlip() {
    return flip.getAsBoolean();
  }

  /** Samples the alliance decision only if this path allows automatic flipping. */
  public boolean shouldFlip(PathPlannerPath path) {
    return path.allowsAllianceFlipping() && shouldFlip();
  }

  /** Applies an authored starting pose in the selected alliance frame. */
  public void resetOdometry(Pose2d authored, boolean flipped) {
    resetPose.accept(flipped ? FlippingUtil.flipFieldPose(authored) : authored);
  }

  private static PathPlannerPath orient(PathPlannerPath path, boolean flipped) {
    // An auto can supply a single cached alliance decision for paths with different settings.
    return flipped && path.allowsAllianceFlipping() ? path.flipPath() : path;
  }

  /** Follows the path, applying the alliance flip only if the path allows it. */
  public Motion follow(
      PathPlannerPath path,
      boolean flipped,
      Predicate<String> conditions,
      Consumer<String> events) {
    return follow(path, flipped, conditions, new PathEvents(events));
  }

  /** Tracks waypoint event levels and branch pulses separately. */
  public Motion follow(
      PathPlannerPath path, boolean flipped, Predicate<String> conditions, PathEvents events) {
    var motion = new Motion(conditions, events);
    motion.startFollower(orient(path, flipped), pose.get(), speeds.get());
    return motion;
  }

  /** Pathfind to an absolute field pose. */
  public Motion pathfind(Pose2d target, PathConstraints constraints) {
    return pathfind(target, constraints, null);
  }

  /** Apply an optional tolerance to the generated route, including all replans. */
  public Motion pathfind(Pose2d target, PathConstraints constraints, EndTolerance tolerance) {
    var motion = new Motion(name -> false, new PathEvents(name -> {}));
    motion.startPathfinding(target, constraints, tolerance);
    return motion;
  }

  /**
   * Samples an absolute field pose once per tick until arrival. An empty sample stops the motion.
   * Before the first target there is no result, otherwise losing the target interrupts the run.
   */
  public Motion pathfind(
      Supplier<Optional<Pose2d>> target, PathConstraints constraints, EndTolerance tolerance) {
    Objects.requireNonNull(target, "target");
    Objects.requireNonNull(constraints, "constraints");
    var motion = new Motion(name -> false, new PathEvents(name -> {}));
    motion.liveRequest =
        () -> target.get().map(goal -> new Motion.PathfindingRequest(goal, constraints, tolerance));
    return motion;
  }

  /** Pathfinds to the transformed root, then follows the supplied graph. */
  public Motion pathfindThenFollow(
      PathPlannerPath path,
      PathConstraints constraints,
      boolean flipped,
      Predicate<String> conditions,
      Consumer<String> events) {
    return pathfindThenFollow(path, constraints, flipped, conditions, new PathEvents(events));
  }

  /** Tracks waypoint event levels and branch pulses for this motion. */
  public Motion pathfindThenFollow(
      PathPlannerPath path,
      PathConstraints constraints,
      boolean flipped,
      Predicate<String> conditions,
      PathEvents events) {
    return pathfindThenFollow(path, constraints, flipped, conditions, events, null);
  }

  /** The supplied constraints and tolerance apply only to the approach. */
  public Motion pathfindThenFollow(
      PathPlannerPath path,
      PathConstraints constraints,
      boolean flipped,
      Predicate<String> conditions,
      PathEvents events,
      EndTolerance tolerance) {
    var motion = new Motion(conditions, events);
    motion.continuation = orient(path, flipped);
    var root = motion.continuation.root().waypoint();
    var heading = root.headingAt(root.position(), pose.get().getRotation());
    motion.startPathfinding(new Pose2d(root.position(), heading), constraints, tolerance);
    return motion;
  }

  /**
   * A single execution. Call tick at the configured loop period and stop when relinquishing
   * control.
   */
  public final class Motion {
    private final Predicate<String> conditions;
    private final PathEvents events;
    private SwerveSetpoint previous;
    private PathFollower follower;

    private record PathfindingRequest(
        Pose2d goal, PathConstraints constraints, EndTolerance tolerance) {}

    private PathfindingRequest pathfinding;
    private Supplier<Optional<PathfindingRequest>> liveRequest;
    private Pose2d reachedGoal;
    private PathPlannerPath continuation;
    private MotionResult.Status status;

    private Motion(Predicate<String> conditions, PathEvents events) {
      this.conditions = conditions;
      this.events = events;
      var measuredModules = moduleVelocities.get();
      if (measuredModules.length != 4) {
        throw new IllegalArgumentException("Expected four measured swerve module states");
      }
      previous = new SwerveSetpoint(speeds.get(), measuredModules, DriveFeedforwards.zeros(4));
    }

    private void startFollower(
        PathPlannerPath path, Pose2d measuredPose, ChassisVelocities measuredSpeeds) {
      if (follower != null) follower.stop();
      follower =
          new PathFollower(
              path,
              measuredPose,
              measuredSpeeds,
              conditions,
              events,
              followerGains,
              loopPeriodSeconds,
              maxBrakingAcceleration,
              moduleConfig,
              maxSteerRadiansPerSecond);
    }

    private void startPathfinding(
        Pose2d goal, PathConstraints constraints, EndTolerance tolerance) {
      startPathfinding(
          new PathfindingRequest(
              Objects.requireNonNull(goal), Objects.requireNonNull(constraints), tolerance),
          pose.get());
    }

    private void startPathfinding(PathfindingRequest request, Pose2d measuredPose) {
      pathfinding = request;
      Pathfinding.setStartPosition(measuredPose.getTranslation());
      Pathfinding.setGoalPosition(request.goal().getTranslation());
    }

    /** Updates the planner, computes a constrained four-module setpoint and emits it. */
    public void tick() {
      if (isFinished()) {
        return;
      }
      var measuredPose = pose.get();
      var measuredSpeeds = speeds.get();
      PathFollower prior = null;
      if (liveRequest != null) {
        Optional<PathfindingRequest> next;
        try {
          next = liveRequest.get();
        } catch (RuntimeException e) {
          stop();
          throw e;
        }
        if (next.isEmpty()) {
          stop();
          return;
        }
        if (!next.get().equals(pathfinding)) {
          // Never drive or report the old endpoint if the replacement is pending or unreachable.
          prior = follower;
          if (prior != null) prior.stop();
          follower = null;
          startPathfinding(next.get(), measuredPose);
        }
      }
      // Retain the request for the result while the authored continuation runs.
      var planner = pathfinding != null && reachedGoal == null ? Pathfinding.getPathfinder() : null;
      if (planner != null && planner.isNewPathAvailable()) {
        var position = measuredPose.getTranslation();
        var active = follower == null ? null : follower.path();
        var target = follower == null ? null : follower.targetForReplan(position, planner);
        var route =
            planner.getPathUpdate(
                position,
                active,
                target,
                pathfinding.constraints(),
                pathfinding.goal().getRotation(),
                pathfinding.tolerance());
        if (route == null) {
          status = MotionResult.Status.NO_ROUTE;
          stop();
          return;
        }
        if (route != active) {
          startFollower(route, measuredPose, measuredSpeeds);
          if (prior != null) follower.continueRotationFrom(prior);
        }
      }
      if (follower == null) {
        holdStill();
        return;
      }
      var desired =
          planner == null
              ? follower.calculate(measuredPose, measuredSpeeds)
              : follower.calculate(
                  measuredPose, measuredSpeeds, planner, pathfinding.constraints());
      previous = generator.generateSetpoint(previous, desired, loopPeriodSeconds);
      output.accept(previous);
      PPLibTelemetry.update(
          measuredPose,
          follower.targetPose(),
          follower.activePathPoses(),
          measuredSpeeds,
          previous.robotRelativeSpeeds());
      if (follower.isFinished()) {
        if (planner != null) reachedGoal = follower.targetPose();
        if (continuation == null) {
          status = MotionResult.Status.REACHED;
        } else {
          startFollower(continuation, measuredPose, measuredSpeeds);
          continuation = null;
        }
      }
    }

    /** True on completion, cancellation or a failed search. */
    public boolean isFinished() {
      return status != null;
    }

    /** Outcome after pathfinding ends. Empty during a run and for ordinary path following. */
    public Optional<MotionResult> result() {
      if (pathfinding == null || !isFinished()) return Optional.empty();
      return Optional.of(new MotionResult(status, pathfinding.goal(), resolvedGoal()));
    }

    private Optional<Pose2d> resolvedGoal() {
      if (reachedGoal != null) return Optional.of(reachedGoal);
      if (follower == null) return Optional.empty();
      // On interruption or a failed replan the previous route may still have a known endpoint.
      // A custom planner can return multiple leaves or a heading chosen only during execution.
      var path = follower.path();
      Waypoint end = null;
      for (var node : path.nodes()) {
        if (!path.outgoing(node.id()).isEmpty()) continue;
        if (end != null || node.waypoint().type() != Waypoint.Type.POSE) return Optional.empty();
        end = node.waypoint();
      }
      return end == null
          ? Optional.empty()
          : Optional.of(new Pose2d(end.position(), end.rotation()));
    }

    /** Stops drive output while preserving measured steering angles. */
    public void stop() {
      if (!isFinished()) status = MotionResult.Status.INTERRUPTED;
      if (follower != null) follower.stop();
      holdStill();
    }

    private void holdStill() {
      var measured = moduleVelocities.get();
      var stopped = new SwerveModuleVelocity[measured.length];
      for (int i = 0; i < measured.length; i++) {
        stopped[i] = new SwerveModuleVelocity(0, measured[i].angle);
      }
      previous = new SwerveSetpoint(new ChassisVelocities(), stopped, DriveFeedforwards.zeros(4));
      output.accept(previous);
      PPLibTelemetry.clearPath();
    }
  }
}
