package com.pathplanner.lib.config;

import java.util.Objects;

/**
 * Feedback gains for remaining path distance (meters), signed cross-track error (meters), and
 * heading error (radians). Both profiled and unprofiled heading control use the rotation gains.
 */
public record PathFollowerGains(
    PIDConstants translation, PIDConstants crossTrack, PIDConstants rotation) {
  /** Default gains used by the robot follower and GUI preview. */
  public static final PathFollowerGains DEFAULT =
      new PathFollowerGains(
          new PIDConstants(4, 0, 0), new PIDConstants(2, 0, 0), new PIDConstants(5, 0, 0));

  public PathFollowerGains {
    Objects.requireNonNull(translation);
    Objects.requireNonNull(crossTrack);
    Objects.requireNonNull(rotation);
  }
}
