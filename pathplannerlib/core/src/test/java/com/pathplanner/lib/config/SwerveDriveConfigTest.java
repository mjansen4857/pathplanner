package com.pathplanner.lib.config;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.pathfinding.Pathfinder;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import com.pathplanner.lib.util.swerve.SwerveSetpointGenerator;
import java.util.List;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.util.Pair;

class SwerveDriveConfigTest {
  private static final double DT = 0.02;

  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  private static RobotConfig config(double current, double friction) {
    var motor = new DCMotor(12, 7.09 * 6.75, 366, 2, 6000 * 2 * Math.PI / 60 / 6.75, 1);
    return new RobotConfig(
        50,
        6,
        new ModuleConfig(.05, friction, motor, current, 0),
        new Translation2d(.3, .3),
        new Translation2d(.3, -.3),
        new Translation2d(-.3, .3),
        new Translation2d(-.3, -.3));
  }

  private static SwerveSetpoint atRest(RobotConfig config) {
    var zero = new ChassisVelocities();
    return new SwerveSetpoint(zero, config.toSwerveModuleStates(zero), DriveFeedforwards.zeros(4));
  }

  // Uses the same four-module fixture and fixed operating conditions as the GUI simulator.
  @Test
  void matchesGuiSteeringFrictionAndCurrentLimits() {
    var robot = config(500, 1.2);
    assertEquals(1.2 * 9.8, robot.maxBrakingAcceleration(), 1e-9);
    var generator = new SwerveSetpointGenerator(robot, 20 * Math.PI);
    var side =
        generator.generateSetpoint(atRest(robot), new ChassisVelocities(0, 2, 0), null, DT, 12);
    for (var module : side.moduleStates()) {
      assertEquals(72, module.angle.getDegrees(), 1e-9);
      assertEquals(0, module.velocity, 1e-9);
    }

    var demand = new ChassisVelocities(20, 0, 0);
    var next = generator.generateSetpoint(atRest(robot), demand, null, DT, 12);
    assertEquals(1.2 * 9.8 * DT, next.robotRelativeSpeeds().vx, 1e-9);
    for (int i = 0; i < 100; i++) {
      next = generator.generateSetpoint(next, demand, null, DT, 12);
    }
    assertTrue(next.robotRelativeSpeeds().vx <= robot.moduleConfig.maxDriveVelocityMPS + 1e-9);

    var limited = config(5, 10);
    var first =
        new SwerveSetpointGenerator(limited, 20 * Math.PI)
            .generateSetpoint(atRest(limited), demand, null, DT, 12);
    double expected = limited.moduleConfig.driveMotor.getTorque(5) / .05 * 4 / 50 * DT;
    assertEquals(expected, first.robotRelativeSpeeds().vx, 1e-9);
    assertEquals(expected / DT, limited.maxBrakingAcceleration(), 1e-9);
  }

  @Test
  void driveUsesConfiguredIntegralGainAndPeriodWithFreshStateForEachRun() {
    var robot = config(500, 1.2);
    var latest = new AtomicReference<>(atRest(robot));
    var gains =
        new PathFollowerGains(
            new PIDConstants(0, 1, 0), new PIDConstants(0, 0, 0), new PIDConstants(0, 0, 0));
    var drive =
        new SwerveDriveConfig(
            robot,
            20 * Math.PI,
            () -> Pose2d.ZERO,
            pose -> {},
            ChassisVelocities::new,
            () -> atRest(robot).moduleStates(),
            latest::set,
            () -> false,
            gains,
            .01);
    var path = PathPlannerPath.startAt(PathPlannerPath.PathNode.translation(1, 0)).build();
    var motion = drive.follow(path, false, name -> false, event -> {});
    motion.tick();
    assertEquals(.01, latest.get().robotRelativeSpeeds().vx, 1e-9);
    motion.tick();
    assertEquals(.02, latest.get().robotRelativeSpeeds().vx, 1e-9);
    drive.follow(path, false, name -> false, event -> {}).tick();
    assertEquals(.01, latest.get().robotRelativeSpeeds().vx, 1e-9);
  }

  @Test
  void adStarApproachHonorsRequestedAcceleration() {
    var robot = config(500, 1.2);
    var latest = new AtomicReference<>(atRest(robot));
    var target = new Pose2d(2, 0, Rotation2d.ZERO);
    var path =
        PathPlannerPath.fromWaypoints(
            List.of(
                Waypoint.pose(
                    target.getTranslation(), target.getRotation(), Waypoint.Limits.DEFAULT)));
    Pathfinding.setPathfinder(
        new Pathfinder() {
          public boolean isNewPathAvailable() {
            return true;
          }

          public PathPlannerPath getCurrentPath(PathConstraints limits, Rotation2d heading) {
            return path;
          }

          public void setStartPosition(Translation2d position) {}

          public void setGoalPosition(Translation2d position) {}

          public void setDynamicObstacles(
              List<Pair<Translation2d, Translation2d>> obstacles, Translation2d position) {}
        });
    try {
      double loopPeriodSeconds = 0.01;
      var drive =
          new SwerveDriveConfig(
              robot,
              20 * Math.PI,
              () -> Pose2d.ZERO,
              pose -> {},
              ChassisVelocities::new,
              () -> atRest(robot).moduleStates(),
              latest::set,
              () -> false,
              loopPeriodSeconds);
      var limits = new PathConstraints(4, .1, 3, 4);
      drive.pathfind(target, limits).tick();
      assertEquals(.1 * loopPeriodSeconds, latest.get().robotRelativeSpeeds().vx, 1e-9);
      drive.pathfindThenFollow(path, limits, false, name -> false, event -> {}).tick();
      assertEquals(.1 * loopPeriodSeconds, latest.get().robotRelativeSpeeds().vx, 1e-9);
    } finally {
      Pathfinding.setPathfinder(null);
    }
  }
}
