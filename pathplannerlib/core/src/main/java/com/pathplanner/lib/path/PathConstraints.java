package com.pathplanner.lib.path;

import static com.pathplanner.lib.path.GraphJson.nonnegative;
import static org.wpilib.units.Units.*;

import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearVelocity;

/**
 * Motion limits for a pathfinding request or an individual waypoint.
 *
 * @param maxVelocityMPS Maximum linear speed in meters per second
 * @param maxAngularVelocityRadPerSec Maximum angular speed in radians per second
 * @param maxAngularAccelerationRadPerSecSq Maximum angular acceleration in radians per second
 *     squared
 */
public record PathConstraints(
    double maxVelocityMPS,
    double maxAngularVelocityRadPerSec,
    double maxAngularAccelerationRadPerSecSq) {
  public PathConstraints {
    nonnegative(maxVelocityMPS, "maxVelocity");
    nonnegative(maxAngularVelocityRadPerSec, "maxAngularVelocity");
    nonnegative(maxAngularAccelerationRadPerSecSq, "maxAngularAcceleration");
  }

  /** Creates limits from WPILib measures. */
  public PathConstraints(
      LinearVelocity maxVelocity,
      AngularVelocity maxAngularVelocity,
      AngularAcceleration maxAngularAcceleration) {
    this(
        maxVelocity.in(MetersPerSecond),
        maxAngularVelocity.in(RadiansPerSecond),
        maxAngularAcceleration.in(RadiansPerSecondPerSecond));
  }

  public LinearVelocity maxVelocity() {
    return MetersPerSecond.of(maxVelocityMPS);
  }

  public AngularVelocity maxAngularVelocity() {
    return RadiansPerSecond.of(maxAngularVelocityRadPerSec);
  }

  public AngularAcceleration maxAngularAcceleration() {
    return RadiansPerSecondPerSecond.of(maxAngularAccelerationRadPerSecSq);
  }

  /** Applies the tighter of the two limits for each component. */
  public PathConstraints min(PathConstraints other) {
    if (this == other) return this;
    return new PathConstraints(
        Math.min(maxVelocityMPS, other.maxVelocityMPS),
        Math.min(maxAngularVelocityRadPerSec, other.maxAngularVelocityRadPerSec),
        Math.min(maxAngularAccelerationRadPerSecSq, other.maxAngularAccelerationRadPerSecSq));
  }
}
