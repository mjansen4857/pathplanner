package com.pathplanner.lib.config;

/** Proportional, integral, and derivative gains for a single feedback controller. */
public record PIDConstants(double kP, double kI, double kD) {
  public PIDConstants {
    if (!Double.isFinite(kP)
        || !Double.isFinite(kI)
        || !Double.isFinite(kD)
        || kP < 0
        || kI < 0
        || kD < 0) {
      throw new IllegalArgumentException("PID gains must be finite and nonnegative");
    }
  }
}
