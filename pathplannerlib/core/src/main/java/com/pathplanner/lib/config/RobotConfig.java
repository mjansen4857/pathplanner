package com.pathplanner.lib.config;

import static org.wpilib.units.Units.*;

import com.google.gson.JsonObject;
import com.pathplanner.lib.path.GraphJson;
import java.io.*;
import org.ejml.simple.SimpleMatrix;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.*;
import org.wpilib.math.system.DCMotor;
import org.wpilib.system.Filesystem;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/**
 * Configuration class describing everything that needs to be known about the robot to generate
 * trajectories
 */
public class RobotConfig {

  /** The mass of the robot, including bumpers and battery, in KG */
  public final double massKG;

  /** The moment of inertia of the robot, in KG*M^2 */
  public final double MOI;

  /** The drive module config */
  public final ModuleConfig moduleConfig;

  /** Robot-relative locations of each drive module in meters */
  public final Translation2d[] moduleLocations;

  private final SwerveDriveKinematics swerveKinematics;
  private final SimpleMatrix forceKinematics;

  // Pre-calculated values that can be reused for every trajectory generation
  /** Number of drive modules */
  public final int numModules;

  /** The distance from the robot center to each module in meters */
  public final double[] modulePivotDistance;

  /** The force of static friction between the robot's drive wheels and the carpet, in Newtons */
  public final double wheelFrictionForce;

  /** The maximum torque a drive module can apply without slipping the wheels */
  public final double maxTorqueFriction;

  /** Straight-line braking acceleration in m/s², limited by motor current and wheel grip. */
  public double maxBrakingAcceleration() {
    var motor = moduleConfig.driveMotor;
    double current = Math.min(moduleConfig.driveCurrentLimit, motor.stallCurrent);
    double torque = Math.min(motor.getTorque(current) + moduleConfig.torqueLoss, maxTorqueFriction);
    return numModules * torque / (moduleConfig.wheelRadiusMeters * massKG);
  }

  // Validation alerts
  private static final Alert BAD_GUI_CONFIG =
      new Alert("PathPlanner", "gui", "GUI Config Couldn't be loaded", Level.HIGH);

  private static final Alert MOI_ALERT =
      new Alert("PathPlanner", "moi", "MOI Config Mismatch", Level.HIGH);

  private static final Alert MASS_ALERT =
      new Alert("PathPlanner", "mass", "Mass Config Mismatch", Level.HIGH);

  private static final Alert TORQUE_ALERT =
      new Alert("PathPlanner", "torque", "Torque Friction Mismatch", Level.HIGH);

  private static final Alert CURRENT_ALERT =
      new Alert("PathPlanner", "current", "Drive Current Limit Mismatch", Level.HIGH);

  private static final Alert MOTOR_ALERT =
      new Alert("PathPlanner", "driveMotor", "Drive Motor Config Mismatch", Level.HIGH);

  private static final Alert VELOCITY_ALERT =
      new Alert("PathPlanner", "velocity", "Max Drive Velocity Mismatch", Level.HIGH);

  private static final Alert COF_ALERT =
      new Alert("PathPlanner", "wheelCOF", "Wheel COF Mismatch", Level.HIGH);

  private static final Alert RADIUS_ALERT =
      new Alert("PathPlanner", "wheelRadius", "Wheel Radius Mismatch", Level.HIGH);

  private static final Alert LOCATION_ALERT =
      new Alert("PathPlanner", "moduleLocation", "Module Location Mismatch", Level.HIGH);

  /**
   * Create a robot config object for a HOLONOMIC DRIVE robot
   *
   * @param massKG The mass of the robot, including bumpers and battery, in KG
   * @param MOI The moment of inertia of the robot, in KG*M^2
   * @param moduleConfig The drive module config
   * @param moduleOffsets The locations of the module relative to the physical center of the robot.
   *     Only robots with 4 modules are supported, and they should be in FL, FR, BL, BR order.
   */
  public RobotConfig(
      double massKG, double MOI, ModuleConfig moduleConfig, Translation2d... moduleOffsets) {
    this.massKG = massKG;
    this.MOI = MOI;
    this.moduleConfig = moduleConfig;
    if (moduleOffsets.length != 4) {
      throw new IllegalArgumentException(
          "PathPlannerLib currently only supports using 4 swerve modules");
    }
    if (!(massKG > 0 && MOI > 0) || !Double.isFinite(massKG + MOI)) {
      throw new IllegalArgumentException("Mass and moment of inertia must be finite and positive");
    }
    this.moduleLocations = moduleOffsets.clone();
    for (var location : this.moduleLocations) {
      if (!(location.getNorm() > 0) || !Double.isFinite(location.getNorm())) {
        throw new IllegalArgumentException("Module offsets must be finite and nonzero");
      }
    }
    this.swerveKinematics = new SwerveDriveKinematics(this.moduleLocations);
    this.numModules = this.moduleLocations.length;
    this.modulePivotDistance = new double[this.numModules];
    for (int i = 0; i < this.numModules; i++) {
      this.modulePivotDistance[i] = this.moduleLocations[i].getNorm();
    }
    this.wheelFrictionForce = this.moduleConfig.wheelCOF * ((this.massKG / numModules) * 9.8);
    this.maxTorqueFriction = this.wheelFrictionForce * this.moduleConfig.wheelRadiusMeters;
    this.forceKinematics = new SimpleMatrix(this.numModules * 2, 3);
    for (int i = 0; i < this.numModules; i++) {
      Translation2d modPosReciprocal =
          new Translation2d(
              1.0 / this.moduleLocations[i].getNorm(),
              this.moduleLocations[i].getAngle().orElse(Rotation2d.ZERO));
      this.forceKinematics.setRow(i * 2, 0, /* Start Data */ 1, 0, -modPosReciprocal.getY());
      this.forceKinematics.setRow(i * 2 + 1, 0, /* Start Data */ 0, 1, modPosReciprocal.getX());
    }
  }

  /**
   * Create a robot config object for a HOLONOMIC DRIVE robot
   *
   * @param mass The mass of the robot, including bumpers and battery
   * @param MOI The moment of inertia of the robot
   * @param moduleConfig The drive module config
   * @param moduleOffsets The locations of the module relative to the physical center of the robot.
   *     Only robots with 4 modules are supported, and they should be in FL, FR, BL, BR order.
   */
  public RobotConfig(
      Mass mass, MomentOfInertia MOI, ModuleConfig moduleConfig, Translation2d... moduleOffsets) {
    this(mass.in(Kilograms), MOI.in(KilogramSquareMeters), moduleConfig, moduleOffsets);
  }

  /** Convert robot-relative chassis speeds to FL, FR, BL, BR module velocities. */
  public SwerveModuleVelocity[] toSwerveModuleStates(ChassisVelocities speeds) {
    return swerveKinematics.toSwerveModuleVelocities(speeds);
  }

  /** Convert FL, FR, BL, BR module velocities to chassis speeds. */
  public ChassisVelocities toChassisSpeeds(SwerveModuleVelocity[] states) {
    return swerveKinematics.toChassisVelocities(states);
  }

  /**
   * Convert chassis forces (passed as ChassisSpeeds) to individual wheel force vectors
   *
   * @param chassisForces The linear X/Y force and torque acting on the whole robot
   * @return Array of individual wheel force vectors
   */
  public Translation2d[] chassisForcesToWheelForceVectors(ChassisVelocities chassisForces) {
    var chassisForceVector = new SimpleMatrix(3, 1);
    chassisForceVector.setColumn(0, 0, chassisForces.vx, chassisForces.vy, chassisForces.omega);

    // Divide the chassis force vector by numModules since force is additive. All module forces will
    // add up to the chassis force
    var moduleForceMatrix = forceKinematics.mult(chassisForceVector.divide(numModules));

    Translation2d[] forceVectors = new Translation2d[numModules];
    for (int m = 0; m < numModules; m++) {
      double x = moduleForceMatrix.get(m * 2, 0);
      double y = moduleForceMatrix.get(m * 2 + 1, 0);

      forceVectors[m] = new Translation2d(x, y);
    }

    return forceVectors;
  }

  /**
   * Load the robot config from the shared settings file created by the GUI
   *
   * @return RobotConfig matching the robot settings in the GUI
   * @throws IOException if the settings file cannot be read or decoded
   */
  public static RobotConfig fromGUISettings() throws IOException {
    return GraphJson.read(
        Filesystem.getDeployDirectory().toPath().resolve("pathplanner/settings.json"),
        RobotConfig::fromJson);
  }

  /** Construct the swerve configuration saved by the GUI. */
  public static RobotConfig fromJson(JsonObject json) {
    double massKG = GraphJson.number(json, "robotMass");
    double MOI = GraphJson.number(json, "robotMOI");
    double wheelRadius = GraphJson.number(json, "driveWheelRadius");
    double gearing = GraphJson.number(json, "driveGearing");
    if (!(gearing > 0) || !Double.isFinite(gearing)) {
      throw new IllegalArgumentException("Expected positive drive gearing");
    }
    double frictionCurrent = GraphJson.number(json, "frictionTorqueCurrent", 0.0);
    double wheelCOF = GraphJson.number(json, "wheelCOF");
    String driveMotor = GraphJson.string(json, "driveMotorType");
    double driveCurrentLimit = GraphJson.number(json, "driveCurrentLimit");
    org.wpilib.math.system.DCMotor gearbox =
        switch (driveMotor) {
          case "krakenX60" -> DCMotor.getKrakenX60(1);
          case "krakenX60FOC" -> DCMotor.getKrakenX60Foc(1);
          case "falcon500" -> DCMotor.getFalcon500(1);
          case "falcon500FOC" -> DCMotor.getFalcon500Foc(1);
          case "vortex" -> DCMotor.getNeoVortex(1);
          case "NEO" -> DCMotor.getNeo(1);
          case "CIM" -> DCMotor.getCIM(1);
          case "miniCIM" -> DCMotor.getMiniCIM(1);
          default -> throw new IllegalArgumentException("Invalid motor type: " + driveMotor);
        };
    gearbox = gearbox.withReduction(gearing);
    var moduleConfig =
        new ModuleConfig(wheelRadius, wheelCOF, gearbox, driveCurrentLimit, frictionCurrent);
    var offsets = new Translation2d[4];
    String[] prefixes = {"fl", "fr", "bl", "br"};
    for (int i = 0; i < prefixes.length; i++) {
      offsets[i] =
          new Translation2d(
              GraphJson.number(json, prefixes[i] + "ModuleX"),
              GraphJson.number(json, prefixes[i] + "ModuleY"));
    }
    return new RobotConfig(massKG, MOI, moduleConfig, offsets);
  }

  /**
   * Checks if this configuration matches the GUI configuration. Loads the GUI config and compares
   * all properties, setting alerts for any mismatches.
   *
   * @return true if all configuration matches GUI config, false if any are invalid or GUI config
   *     cannot be loaded
   */
  public boolean hasValidConfig() {
    RobotConfig guiConfig;
    try {
      guiConfig = RobotConfig.fromGUISettings();
    } catch (IOException e) {
      BAD_GUI_CONFIG.set(true);
      return false;
    }
    return validatePhysicalProperties(guiConfig)
        & validateDriveSystem(guiConfig)
        & validateWheelProperties(guiConfig)
        & validateModuleLocations(guiConfig);
  }

  /**
   * Validates physical properties against GUI configuration.
   *
   * @param guiConfig Configuration loaded from GUI
   * @return true if all physical properties match, false if any are invalid
   */
  private boolean validatePhysicalProperties(RobotConfig guiConfig) {
    if (this.MOI != guiConfig.MOI) {
      MOI_ALERT.setText(String.format("MOI: %.2f vs %.2f", this.MOI, guiConfig.MOI));
      MOI_ALERT.set(true);
      return false;
    }
    if (this.massKG != guiConfig.massKG) {
      MASS_ALERT.setText(String.format("Mass: %.2f vs %.2f kg", this.massKG, guiConfig.massKG));
      MASS_ALERT.set(true);
      return false;
    }
    if (this.maxTorqueFriction != guiConfig.maxTorqueFriction) {
      TORQUE_ALERT.setText(
          String.format(
              "Torque Friction: %.2f vs %.2f",
              this.maxTorqueFriction, guiConfig.maxTorqueFriction));
      TORQUE_ALERT.set(true);
      return false;
    }
    return true;
  }

  /**
   * Validates drive system configuration against GUI configuration.
   *
   * @param guiConfig Configuration loaded from GUI
   * @return true if all drive system properties match, false if any are invalid
   */
  private boolean validateDriveSystem(RobotConfig guiConfig) {
    if (this.moduleConfig.driveCurrentLimit != guiConfig.moduleConfig.driveCurrentLimit) {
      CURRENT_ALERT.setText(
          String.format(
              "Drive Current Limit: %.2f vs %.2f",
              this.moduleConfig.driveCurrentLimit, guiConfig.moduleConfig.driveCurrentLimit));
      CURRENT_ALERT.set(true);
      return false;
    }
    if (!this.moduleConfig.driveMotor.equals(guiConfig.moduleConfig.driveMotor)) {
      MOTOR_ALERT.setText("Drive Motor configurations differ");
      MOTOR_ALERT.set(true);
      return false;
    }
    if (this.moduleConfig.maxDriveVelocityMPS != guiConfig.moduleConfig.maxDriveVelocityMPS) {
      VELOCITY_ALERT.setText(
          String.format(
              "Max Drive Velocity: %.2f vs %.2f m/s",
              this.moduleConfig.maxDriveVelocityMPS, guiConfig.moduleConfig.maxDriveVelocityMPS));
      VELOCITY_ALERT.set(true);
      return false;
    }
    return true;
  }

  /**
   * Validates wheel properties against GUI configuration.
   *
   * @param guiConfig Configuration loaded from GUI
   * @return true if all wheel properties match, false if any are invalid
   */
  private boolean validateWheelProperties(RobotConfig guiConfig) {
    if (this.moduleConfig.wheelCOF != guiConfig.moduleConfig.wheelCOF) {
      COF_ALERT.setText(
          String.format(
              "Wheel COF: %.2f vs %.2f",
              this.moduleConfig.wheelCOF, guiConfig.moduleConfig.wheelCOF));
      COF_ALERT.set(true);
      return false;
    }
    if (this.moduleConfig.wheelRadiusMeters != guiConfig.moduleConfig.wheelRadiusMeters) {
      RADIUS_ALERT.setText(
          String.format(
              "Wheel Radius: %.3f vs %.3f m",
              this.moduleConfig.wheelRadiusMeters, guiConfig.moduleConfig.wheelRadiusMeters));
      RADIUS_ALERT.set(true);
      return false;
    }
    return true;
  }

  /**
   * Validates module locations against GUI configuration.
   *
   * @param guiConfig Configuration loaded from GUI
   * @return true if all module locations match, false if any are invalid
   */
  private boolean validateModuleLocations(RobotConfig guiConfig) {
    if (this.moduleLocations.length != guiConfig.moduleLocations.length) {
      LOCATION_ALERT.setText("Number of modules does not match GUI configuration");
      LOCATION_ALERT.set(true);
      return false;
    }
    StringBuilder locationDifferences = new StringBuilder();
    boolean hasLocationMismatch = false;
    for (int i = 0; i < this.moduleLocations.length; i++) {
      if (!this.moduleLocations[i].equals(guiConfig.moduleLocations[i])) {
        locationDifferences.append(
            String.format(
                "Module %d: %s vs %s | ",
                i, this.moduleLocations[i].toString(), guiConfig.moduleLocations[i].toString()));
        hasLocationMismatch = true;
      }
    }
    if (hasLocationMismatch) {
      LOCATION_ALERT.setText(locationDifferences.toString());
      LOCATION_ALERT.set(true);
      return false;
    }
    return true;
  }
}
