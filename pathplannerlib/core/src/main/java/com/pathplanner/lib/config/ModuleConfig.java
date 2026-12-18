package com.pathplanner.lib.config;

import org.wpilib.math.system.DCMotor;

/** Configuration class describing a robot's drive module */
public class ModuleConfig {

  /** Wheel radius in meters */
  public final double wheelRadiusMeters;

  /** The max RPM that the drive motor can reach while actually driving the robot at full output. */
  public final double maxDriveVelocityMPS;

  /** The coefficient of friction between the drive wheel and the carpet. */
  public final double wheelCOF;

  /** The DCMotor representing the drive gearbox, including gear reduction */
  public final org.wpilib.math.system.DCMotor driveMotor;

  /** The current limit of the drive motor, in Amps */
  public final double driveCurrentLimit;

  /** Max drive motor velocity in MPS */
  public final double maxDriveVelocityRadPerSec;

  /**
   * The amount of motor torque lost while driving. Calculated by getting the torque of the motor at
   * the motor's max speed under load.
   */
  public final double torqueLoss;

  /**
   * Configure a module with a geared motor and the current needed to overcome drivetrain friction.
   */
  public ModuleConfig(
      double wheelRadiusMeters,
      double wheelCOF,
      DCMotor driveMotor,
      double driveCurrentLimit,
      double frictionTorqueCurrent) {
    if (!(wheelRadiusMeters > 0
            && wheelCOF > 0
            && driveCurrentLimit > 0
            && frictionTorqueCurrent >= 0)
        || !Double.isFinite(
            wheelRadiusMeters + wheelCOF + driveCurrentLimit + frictionTorqueCurrent)) {
      throw new IllegalArgumentException("Invalid swerve module configuration");
    }
    this.wheelRadiusMeters = wheelRadiusMeters;
    this.wheelCOF = wheelCOF;
    this.driveMotor = driveMotor;
    this.driveCurrentLimit = driveCurrentLimit;
    torqueLoss = driveMotor.getTorque(frictionTorqueCurrent);
    maxDriveVelocityRadPerSec = Math.max(0, driveMotor.getVelocity(torqueLoss, 12.0));
    maxDriveVelocityMPS = maxDriveVelocityRadPerSec * wheelRadiusMeters;
  }
}
