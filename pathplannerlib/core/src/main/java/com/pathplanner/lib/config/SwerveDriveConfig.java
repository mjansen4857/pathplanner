package com.pathplanner.lib.config;

import com.pathplanner.lib.controllers.PathEvents;
import com.pathplanner.lib.controllers.PathFollower;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.FlippingUtil;
import com.pathplanner.lib.util.PPLibTelemetry;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import com.pathplanner.lib.util.swerve.SwerveSetpointGenerator;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Predicate;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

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
  private final Supplier<SwerveModuleVelocity[]> modules;
  private final Consumer<SwerveSetpoint> output;
  private final BooleanSupplier flip;
  private final SwerveSetpointGenerator generator;
  private final double maxBrakingAcceleration;

  /** Configures a four-module drivetrain. Module order is FL, FR, BL, BR. */
  public SwerveDriveConfig(
      RobotConfig config,
      double maxSteerRadiansPerSecond,
      Supplier<Pose2d> pose,
      Consumer<Pose2d> resetPose,
      Supplier<ChassisVelocities> speeds,
      Supplier<SwerveModuleVelocity[]> modules,
      Consumer<SwerveSetpoint> output,
      BooleanSupplier flip) {
    this(
        config,
        maxSteerRadiansPerSecond,
        pose,
        resetPose,
        speeds,
        modules,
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
      Supplier<SwerveModuleVelocity[]> modules,
      Consumer<SwerveSetpoint> output,
      BooleanSupplier flip,
      double loopPeriodSeconds) {
    this(
        config,
        maxSteerRadiansPerSecond,
        pose,
        resetPose,
        speeds,
        modules,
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
      Supplier<SwerveModuleVelocity[]> modules,
      Consumer<SwerveSetpoint> output,
      BooleanSupplier flip,
      PathFollowerGains followerGains) {
    this(
        config,
        maxSteerRadiansPerSecond,
        pose,
        resetPose,
        speeds,
        modules,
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
      Supplier<SwerveModuleVelocity[]> modules,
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
    this.modules = Objects.requireNonNull(modules);
    this.output = Objects.requireNonNull(output);
    this.flip = Objects.requireNonNull(flip);
    this.maxBrakingAcceleration = config.maxBrakingAcceleration();
    this.generator = new SwerveSetpointGenerator(config, maxSteerRadiansPerSecond);
  }

  /** Samples the alliance transformation once at the start of a run. */
  public boolean shouldFlip() {
    return flip.getAsBoolean();
  }

  /** Applies an authored starting pose in the selected alliance frame. */
  public void resetOdometry(Pose2d authored, boolean flipped) {
    resetPose.accept(flipped ? FlippingUtil.flipFieldPose(authored) : authored);
  }

  /** Starts following an authored graph using the current measured pose. */
  public Motion follow(
      PathPlannerPath path,
      boolean flipped,
      Predicate<String> conditions,
      Consumer<String> events) {
    return follow(path, flipped, conditions, new PathEvents(events));
  }

  /** Tracks waypoint event levels and branch pulses for this motion. */
  public Motion follow(
      PathPlannerPath path, boolean flipped, Predicate<String> conditions, PathEvents events) {
    var motion = new Motion(conditions, events);
    motion.startFollower(flipped ? path.flipPath() : path);
    return motion;
  }

  /** Starts AD* toward an absolute field pose. */
  public Motion pathfind(Pose2d target, PathConstraints constraints) {
    var motion = new Motion(name -> false, new PathEvents(name -> {}));
    motion.startPathfinding(target, constraints);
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
    var motion = new Motion(conditions, events);
    motion.continuation = flipped ? path.flipPath() : path;
    var root = motion.continuation.root().waypoint();
    var heading = root.headingAt(root.position(), pose.get().getRotation());
    motion.startPathfinding(new Pose2d(root.position(), heading), constraints);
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
    private Pose2d goal;
    private PathConstraints constraints;
    private PathPlannerPath continuation;
    private boolean finished;

    private Motion(Predicate<String> conditions, PathEvents events) {
      this.conditions = conditions;
      this.events = events;
      var measuredModules = modules.get();
      if (measuredModules.length != 4) {
        throw new IllegalArgumentException("Expected four measured swerve module states");
      }
      previous = new SwerveSetpoint(speeds.get(), measuredModules, DriveFeedforwards.zeros(4));
    }

    private void startFollower(PathPlannerPath path) {
      if (follower != null) follower.stop();
      follower =
          new PathFollower(
              path,
              pose.get(),
              speeds.get(),
              conditions,
              events,
              followerGains,
              loopPeriodSeconds,
              maxBrakingAcceleration);
    }

    private void startPathfinding(Pose2d goal, PathConstraints constraints) {
      this.goal = Objects.requireNonNull(goal);
      this.constraints = Objects.requireNonNull(constraints);
      Pathfinding.ensureInitialized();
      Pathfinding.setStartPosition(pose.get().getTranslation());
      Pathfinding.setGoalPosition(goal.getTranslation());
    }

    /** Updates the planner, computes a constrained four-module setpoint and emits it. */
    public void tick() {
      if (finished) {
        return;
      }
      if (goal != null && Pathfinding.isNewPathAvailable()) {
        var route = Pathfinding.getCurrentPath(constraints, goal.getRotation());
        if (route == null) {
          if (follower != null) follower.stop();
          follower = null;
        } else {
          startFollower(route);
        }
      }
      if (follower == null) {
        stop();
        return;
      }
      var measuredPose = pose.get();
      var measuredSpeeds = speeds.get();
      var desired = follower.calculate(measuredPose, measuredSpeeds);
      var pathfindingLimits = goal != null && !constraints.unlimited() ? constraints : null;
      previous =
          generator.generateSetpoint(previous, desired, pathfindingLimits, loopPeriodSeconds);
      output.accept(previous);
      PPLibTelemetry.update(
          measuredPose,
          follower.targetPose(),
          follower.activePathPoses(),
          measuredSpeeds,
          previous.robotRelativeSpeeds());
      if (follower.isFinished()) {
        goal = null;
        if (continuation == null) {
          finished = true;
        } else {
          startFollower(continuation);
          continuation = null;
        }
      }
    }

    /** Returns whether the final graph node completed. */
    public boolean isFinished() {
      return finished;
    }

    /** Stops drive output while preserving measured steering angles. */
    public void stop() {
      var measured = modules.get();
      var stopped = new SwerveModuleVelocity[measured.length];
      for (int i = 0; i < measured.length; i++) {
        stopped[i] = new SwerveModuleVelocity(0, measured[i].angle);
      }
      previous = new SwerveSetpoint(new ChassisVelocities(), stopped, DriveFeedforwards.zeros(4));
      output.accept(previous);
      PPLibTelemetry.clearPath();
      if (follower != null) follower.stop();
    }
  }
}
