package com.pathplanner.lib.controllers;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.PathFollowerGains;
import com.pathplanner.lib.config.SwerveDriveConfig;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.*;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.pathfinding.Pathfinder;
import java.util.BitSet;
import java.util.List;
import java.util.Objects;
import java.util.function.Consumer;
import java.util.function.Predicate;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;

/** Per-run graph traversal and holonomic feedback, independent of the WPILib scheduler. */
public final class PathFollower {
  private final PathPlannerPath path;
  private PathConstraints activeConstraints;
  private PathConstraints pathfindingConstraints;
  private final double maxBrakingAcceleration;
  private final Predicate<String> condition;
  private final PathEvents events;
  private List<String> activeEvents = List.of();
  private final PIDController translationController;
  private final PIDController crossTrackController;
  private final PIDController directRotationController;
  private final ProfiledPIDController rotationController;
  private Translation2d segmentStart;
  private Rotation2d heldHeading;
  private double previousOmega;
  private PathNode target;
  private PathBranch incoming;
  private final BitSet emitted = new BitSet();
  private boolean finished;
  private Pose2d targetPose;

  /** Uses the GUI's 20 ms loop and default feedback gains. Starts by targeting the root. */
  public PathFollower(
      PathPlannerPath path,
      Pose2d initialPose,
      ChassisVelocities initialSpeeds,
      Predicate<String> condition,
      Consumer<String> event) {
    this(
        path,
        initialPose,
        initialSpeeds,
        condition,
        event,
        SwerveDriveConfig.DEFAULT_LOOP_PERIOD_SECONDS);
  }

  /** Uses the default feedback gains and the caller's control loop period. */
  public PathFollower(
      PathPlannerPath path,
      Pose2d initialPose,
      ChassisVelocities initialSpeeds,
      Predicate<String> condition,
      Consumer<String> event,
      double periodSeconds) {
    this(
        path,
        initialPose,
        initialSpeeds,
        condition,
        new PathEvents(event),
        PathFollowerGains.DEFAULT,
        periodSeconds);
  }

  /** Follows waypoint event levels and branch marker pulses separately. */
  public PathFollower(
      PathPlannerPath path,
      Pose2d initialPose,
      ChassisVelocities initialSpeeds,
      Predicate<String> condition,
      PathEvents events,
      double periodSeconds) {
    this(
        path,
        initialPose,
        initialSpeeds,
        condition,
        events,
        PathFollowerGains.DEFAULT,
        periodSeconds);
  }

  public PathFollower(
      PathPlannerPath path,
      Pose2d initialPose,
      ChassisVelocities initialSpeeds,
      Predicate<String> condition,
      Consumer<String> event,
      double translationGain,
      double crossTrackGain,
      double rotationGain,
      double periodSeconds) {
    this(
        path,
        initialPose,
        initialSpeeds,
        condition,
        new PathEvents(event),
        new PathFollowerGains(
            new PIDConstants(translationGain, 0, 0),
            new PIDConstants(crossTrackGain, 0, 0),
            new PIDConstants(rotationGain, 0, 0)),
        periodSeconds);
  }

  /** Tracks a path with independent feedback state at the configured loop period. */
  public PathFollower(
      PathPlannerPath path,
      Pose2d initialPose,
      ChassisVelocities initialSpeeds,
      Predicate<String> condition,
      PathEvents events,
      PathFollowerGains gains,
      double periodSeconds) {
    this(
        path,
        initialPose,
        initialSpeeds,
        condition,
        events,
        gains,
        periodSeconds,
        Double.POSITIVE_INFINITY);
  }

  /** Tracks a path with the supplied straight-line braking acceleration in m/s². */
  public PathFollower(
      PathPlannerPath path,
      Pose2d initialPose,
      ChassisVelocities initialSpeeds,
      Predicate<String> condition,
      PathEvents events,
      PathFollowerGains gains,
      double periodSeconds,
      double maxBrakingAcceleration) {
    if (!(maxBrakingAcceleration > 0))
      throw new IllegalArgumentException("Braking acceleration must be positive");
    this.maxBrakingAcceleration = maxBrakingAcceleration;
    if (!(periodSeconds > 0) || !Double.isFinite(periodSeconds))
      throw new IllegalArgumentException("Loop period must be finite and positive");
    this.path = Objects.requireNonNull(path);
    this.condition = Objects.requireNonNull(condition);
    this.events = Objects.requireNonNull(events);
    translationController = pid(gains.translation(), periodSeconds);
    crossTrackController = pid(gains.crossTrack(), periodSeconds);
    var rotation = gains.rotation();
    directRotationController = pid(rotation, periodSeconds);
    directRotationController.enableContinuousInput(-Math.PI, Math.PI);
    target = path.root();
    activeConstraints = target.waypoint().constraints();
    segmentStart = initialPose.getTranslation();
    rotationController =
        new ProfiledPIDController(
            rotation.kP(),
            rotation.kI(),
            rotation.kD(),
            rotationLimits(activeConstraints),
            periodSeconds);
    rotationController.enableContinuousInput(-Math.PI, Math.PI);
    previousOmega = initialSpeeds.omega;
    rotationController.reset(initialPose.getRotation().getRadians(), previousOmega);
    enterNode(initialPose);
  }

  private static PIDController pid(PIDConstants gains, double periodSeconds) {
    return new PIDController(gains.kP(), gains.kI(), gains.kD(), periodSeconds);
  }

  private static TrapezoidProfile.Constraints rotationLimits(PathConstraints limits) {
    // WPILib requires positive profile constraints. A zero limit bypasses this profile in
    // calculate.
    if (limits.maxAngularVelocityRadPerSec() == 0
        || limits.maxAngularAccelerationRadPerSecSq() == 0) {
      return new TrapezoidProfile.Constraints(1, 1);
    }
    return new TrapezoidProfile.Constraints(
        limits.maxAngularVelocityRadPerSec(), limits.maxAngularAccelerationRadPerSecSq());
  }

  private void updateConstraints() {
    activeConstraints = target.waypoint().constraints();
    // A custom planner can return waypoints with limits higher than the requested ones.
    if (pathfindingConstraints != null) {
      activeConstraints = activeConstraints.min(pathfindingConstraints);
    }
    rotationController.setConstraints(rotationLimits(activeConstraints));
  }

  private void enterNode(Pose2d pose) {
    heldHeading = pose.getRotation();
    updateTargetPose(pose);
    setTargetEvents(target.waypoint().events());
  }

  private void setTargetEvents(List<String> next) {
    var previous = activeEvents;
    activeEvents = next;
    if (!previous.isEmpty() || !next.isEmpty()) {
      events.changeTarget().accept(previous, next);
    }
  }

  /** Ends targeting and releases any held waypoint events. Safe to call after completion. */
  public void stop() {
    finished = true;
    setTargetEvents(List.of());
  }

  private void updateTargetPose(Pose2d pose) {
    Waypoint wp = target.waypoint();
    Rotation2d fallback =
        wp.type() == Waypoint.Type.POINT_TOWARDS ? pose.getRotation() : heldHeading;
    targetPose = new Pose2d(wp.position(), wp.headingAt(pose.getTranslation(), fallback));
  }

  private void emitBranchEvents(Translation2d position) {
    if (incoming == null) return;
    Translation2d end = target.waypoint().position();
    double length = segmentStart.getDistance(end);
    if (length == 0) return;
    double ratio = position.getDistance(end) / length;
    for (int i = 0; i < incoming.events().size(); i++) {
      var assignment = incoming.events().get(i);
      if (!emitted.get(i) && ratio <= 1.0 - assignment.position()) {
        emitted.set(i);
        events.pulse().accept(assignment.name());
      }
    }
  }

  private double progress(Translation2d pos) {
    Translation2d delta = target.waypoint().position().minus(segmentStart);
    double lengthSquared = delta.getX() * delta.getX() + delta.getY() * delta.getY();
    if (lengthSquared == 0) return 0;
    Translation2d fromStart = pos.minus(segmentStart);
    return Math.clamp(
        (delta.getX() * fromStart.getX() + delta.getY() * fromStart.getY()) / lengthSquared, 0, 1);
  }

  private boolean eligible(Transition transition, Translation2d pos) {
    if (transition instanceof ConditionTransition named) return condition.test(named.name());
    double distance = ((DistanceTransition) transition).meters();
    Translation2d end = target.waypoint().position();
    double length = segmentStart.getDistance(end);
    return pos.getDistance(end) <= distance
        || (length >= 1e-6 && progress(pos) > Math.clamp(1 - distance / length, 0, 1));
  }

  /**
   * Evaluate the active node and return the desired robot-relative chassis velocity for one tick.
   */
  public ChassisVelocities calculate(Pose2d pose, ChassisVelocities speeds) {
    return calculate(pose, speeds, null, null);
  }

  /** Follow a generated route with its requested limits and the planner's handoff checks. */
  public ChassisVelocities calculate(
      Pose2d pose,
      ChassisVelocities speeds,
      Pathfinder planner,
      PathConstraints pathfindingConstraints) {
    if (finished) return new ChassisVelocities();
    if (planner != null) Objects.requireNonNull(pathfindingConstraints);
    else if (pathfindingConstraints != null) {
      throw new IllegalArgumentException("Pathfinding constraints require a planner");
    }
    if (this.pathfindingConstraints != pathfindingConstraints) {
      this.pathfindingConstraints = pathfindingConstraints;
      updateConstraints();
    }
    var pos = pose.getTranslation();
    emitBranchEvents(pos);
    for (PathBranch edge : path.outgoing(target.id())) {
      if (eligible(edge.transition(), pos) && canAdvance(edge, pos, planner)) {
        boolean wasUnprofiled = target.waypoint().unprofiled();
        segmentStart = target.waypoint().position();
        incoming = edge;
        target = path.node(edge.targetId());
        emitted.clear();
        crossTrackController.reset();
        if (!wasUnprofiled && target.waypoint().unprofiled()) directRotationController.reset();
        if (wasUnprofiled && !target.waypoint().unprofiled()) {
          rotationController.reset(pose.getRotation().getRadians(), speeds.omega);
        }
        updateConstraints();
        enterNode(pose);
        emitBranchEvents(pos);
        break;
      }
    }
    updateTargetPose(pose);
    var waypoint = target.waypoint();
    var toTarget = waypoint.position().minus(pos);
    double distance = toTarget.getNorm();
    double angleError = targetPose.getRotation().minus(pose.getRotation()).getRadians();
    if (path.outgoing(target.id()).isEmpty()
        && distance <= target.endTolerance().distanceMeters()
        && Math.abs(angleError) <= target.endTolerance().angleRadians()) {
      stop();
      return new ChassisVelocities();
    }

    var segment = waypoint.position().minus(segmentStart);
    var fromStart = pos.minus(segmentStart);
    double cross = segment.getX() * fromStart.getY() - segment.getY() * fromStart.getX();
    double crossTrackError = pos.getDistance(segmentStart.plus(segment.times(progress(pos))));
    double correction = crossTrackController.calculate(0, Math.copySign(crossTrackError, cross));
    var direction = toTarget.getAngle().orElse(Rotation2d.ZERO);
    double remaining = distance + path.distanceToEnd(target.id());
    double linear =
        distance == 0
            ? 0
            : Math.clamp(
                translationController.calculate(0, remaining),
                0,
                activeConstraints.maxVelocityMPS());
    double vx = linear * direction.getCos() + correction * direction.getSin();
    double vy = linear * direction.getSin() - correction * direction.getCos();
    double speedLimit = activeConstraints.maxVelocityMPS();
    if (Double.isFinite(maxBrakingAcceleration)) {
      // Reserve one tick of travel and leave room for PID corrections below 1 m/s.
      double travel = Math.hypot(speeds.vx, speeds.vy) * translationController.getPeriod();
      double brakingDistance = Math.max(0, remaining - travel);
      double brakingLimit = Math.max(1.0, Math.sqrt(2 * maxBrakingAcceleration * brakingDistance));
      speedLimit = Math.min(speedLimit, brakingLimit);
    }
    // The cross-track correction also contributes to the robot's linear speed.
    double requestedSpeed = Math.hypot(vx, vy);
    if (requestedSpeed > speedLimit) {
      double scale = speedLimit / requestedSpeed;
      vx *= scale;
      vy *= scale;
    }
    double omega = 0;
    double maxOmega = activeConstraints.maxAngularVelocityRadPerSec();
    double maxStep =
        activeConstraints.maxAngularAccelerationRadPerSecSq() * rotationController.getPeriod();
    if (maxStep == 0 || maxOmega == 0) {
      rotationController.reset(pose.getRotation().getRadians(), speeds.omega);
    } else {
      double heading = pose.getRotation().getRadians();
      double goal = targetPose.getRotation().getRadians();
      omega =
          waypoint.unprofiled()
              ? directRotationController.calculate(heading, goal)
              : rotationController.calculate(heading, goal);
      // Both direct feedback and the PID correction on a profile can exceed the requested limits.
      omega = Math.clamp(omega, previousOmega - maxStep, previousOmega + maxStep);
      omega = Math.clamp(omega, -maxOmega, maxOmega);
    }
    previousOmega = omega;
    return new ChassisVelocities(vx, vy, omega).toRobotRelative(pose.getRotation());
  }

  public boolean isFinished() {
    return finished;
  }

  private boolean canAdvance(PathBranch edge, Translation2d position, Pathfinder planner) {
    return planner == null
        || planner.canAdvance(
            position,
            target.waypoint().position(),
            path.node(edge.targetId()).waypoint().position());
  }

  /** Account for a distance handoff due this tick without firing events or changing state. */
  public PathNode targetForReplan(Translation2d position, Pathfinder planner) {
    var outgoing = path.outgoing(target.id());
    if (outgoing.size() == 1) {
      var edge = outgoing.getFirst();
      if (edge.transition() instanceof DistanceTransition
          && eligible(edge.transition(), position)
          && canAdvance(edge, position, planner)) return path.node(edge.targetId());
    }
    return target;
  }

  /** Limits for the active waypoint, including the requested limits during pathfinding. */
  public PathConstraints activeConstraints() {
    return activeConstraints;
  }

  /** The path currently being followed. */
  public PathPlannerPath path() {
    return path;
  }

  public PathNode targetNode() {
    return target;
  }

  public Pose2d targetPose() {
    return targetPose;
  }

  /** The segment currently being tracked, in the coordinate frame of the path. */
  public List<Pose2d> activePathPoses() {
    return List.of(new Pose2d(segmentStart, heldHeading), targetPose);
  }
}
