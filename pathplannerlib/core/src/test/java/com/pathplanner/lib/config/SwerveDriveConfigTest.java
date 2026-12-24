package com.pathplanner.lib.config;

import static org.junit.jupiter.api.Assertions.*;
import static org.wpilib.units.Units.*;

import com.pathplanner.lib.controllers.PathEvents;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.pathfinding.GridPathfinder;
import com.pathplanner.lib.pathfinding.Pathfinder;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import com.pathplanner.lib.util.swerve.SwerveSetpointGenerator;
import java.io.File;
import java.net.URISyntaxException;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Nested;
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

  @Nested
  class PathfindingMotion {
    final RobotConfig robot = config(500, 1.2);
    final AtomicReference<Pose2d> pose = new AtomicReference<>(Pose2d.ZERO);
    final AtomicReference<SwerveSetpoint> output = new AtomicReference<>(atRest(robot));
    final PathConstraints limits = new PathConstraints(2, Math.PI, 2 * Math.PI);
    final SwerveDriveConfig drive =
        new SwerveDriveConfig(
            robot,
            20 * Math.PI,
            pose::get,
            pose::set,
            ChassisVelocities::new,
            () -> atRest(robot).moduleStates(),
            output::set,
            () -> false);

    @BeforeEach
    void installPlanner() throws URISyntaxException {
      var grid = getClass().getResource("/pathplanner/pathfinding/fine-grid.json");
      Pathfinding.setPathfinder(new GridPathfinder(new File(grid.toURI())));
    }

    @AfterEach
    void resetPlanner() {
      Pathfinding.setPathfinder(null);
    }

    @Test
    void pathfindingLimitsEndWhenTheAuthoredPathStarts() {
      var path =
          PathPlannerPath.startAt(PathPlannerPath.PathNode.translation(.3, 0).withMaxVelocity(.12))
              .withWaypoint(PathPlannerPath.PathNode.translation(1, 0).withMaxVelocity(.16))
              .build();
      var cap = new PathConstraints(.05, 1, 2);
      var manual = drive.follow(path, false, name -> false, event -> {});
      manual.tick();
      assertEquals(.12, output.get().robotRelativeSpeeds().vx, 1e-9);
      manual.stop();
      var joined = drive.pathfindThenFollow(path, cap, false, name -> false, event -> {});
      joined.tick();
      assertEquals(.05, output.get().robotRelativeSpeeds().vx, 1e-9);
      pose.set(new Pose2d(.3, 0, Rotation2d.ZERO));
      joined.tick();
      joined.tick();
      assertFalse(joined.isFinished());
      assertEquals(.16, output.get().robotRelativeSpeeds().vx, 1e-9);
    }

    @Test
    void tightToleranceDrivesOneCentimeterWithinOneCell() {
      var motion =
          drive.pathfind(
              new Pose2d(.01, 0, Rotation2d.ZERO),
              limits,
              new EndTolerance(.002, Math.toRadians(2)));
      motion.tick();
      assertFalse(motion.isFinished());
      assertTrue(output.get().robotRelativeSpeeds().vx > 0);
      assertEquals(0, output.get().robotRelativeSpeeds().vy, 1e-9);
      pose.set(new Pose2d(.009, 0, Rotation2d.ZERO));
      motion.tick();
      assertTrue(motion.isFinished());
    }

    @Test
    void headingChangesWithoutTranslation() {
      var motion = drive.pathfind(new Pose2d(0, 0, Rotation2d.fromDegrees(90)), limits);
      for (int i = 0; i < 3; ++i) motion.tick();
      assertFalse(motion.isFinished());
      assertTrue(output.get().robotRelativeSpeeds().omega > 0);
      assertEquals(0, output.get().robotRelativeSpeeds().vx, 1e-9);
      assertEquals(0, output.get().robotRelativeSpeeds().vy, 1e-9);
      pose.set(new Pose2d(0, 0, Rotation2d.fromDegrees(89)));
      motion.tick();
      assertTrue(motion.isFinished());
    }

    @Test
    void losingTheOnlyRouteStopsMotionAndAllowsANewCommand() {
      pose.set(new Pose2d(-.3, 0, Rotation2d.ZERO));
      var goal = new Pose2d(.3, 0, Rotation2d.ZERO);
      var motion = drive.pathfind(goal, limits);
      motion.tick();
      assertTrue(output.get().robotRelativeSpeeds().vx > 0);
      Pathfinding.setDynamicObstacles(
          List.of(Pair.of(new Translation2d(0, -.2), new Translation2d(0, .2))),
          pose.get().getTranslation());
      motion.tick();
      assertTrue(motion.isFinished());
      assertEquals(0, output.get().robotRelativeSpeeds().vx);
      assertEquals(0, output.get().robotRelativeSpeeds().vy);
      assertEquals(0, output.get().robotRelativeSpeeds().omega);
      Pathfinding.setDynamicObstacles(List.of(), pose.get().getTranslation());
      motion.tick();
      assertTrue(motion.isFinished());
      var retry = drive.pathfind(goal, limits);
      retry.tick();
      assertFalse(retry.isFinished());
      assertTrue(output.get().robotRelativeSpeeds().vx > 0);
      pose.set(goal);
      retry.tick();
      assertTrue(retry.isFinished());
    }

    @Test
    void canceledRequestCannotConsumeTheNextGoal() {
      var wall = Pair.of(new Translation2d(0, -.2), new Translation2d(0, .2));
      pose.set(new Pose2d(-.3, 0, Rotation2d.ZERO));
      var old = drive.pathfind(new Pose2d(.3, 0, Rotation2d.ZERO), limits);
      Pathfinding.setDynamicObstacles(List.of(wall), pose.get().getTranslation());
      old.stop();
      var next = drive.pathfind(new Pose2d(-.1, 0, Rotation2d.ZERO), limits);
      old.tick();
      assertTrue(old.isFinished());
      assertTrue(Pathfinding.isNewPathAvailable());
      next.tick();
      assertFalse(Pathfinding.isNewPathAvailable());
      assertTrue(output.get().robotRelativeSpeeds().vx > 0);
      pose.set(new Pose2d(-.1, 0, Rotation2d.ZERO));
      next.tick();
      assertTrue(next.isFinished());
    }

    @Test
    void successfulApproachHandsOffToBlockedAuthoredRoot() {
      pose.set(new Pose2d(-.2, 0, Rotation2d.ZERO));
      var goal = new Pose2d(.18, 0, Rotation2d.ZERO);
      var path =
          PathPlannerPath.startAt(
                  PathPlannerPath.PathNode.translation(.18, 0)
                      .withEndTolerance(.01, Rotation2d.fromDegrees(2))
                      .withEventOnTarget("root"))
              .build();
      Pathfinding.setDynamicObstacles(
          List.of(Pair.of(goal.getTranslation(), goal.getTranslation())),
          pose.get().getTranslation());
      var events = new ArrayList<String>();
      var motion =
          drive.pathfindThenFollow(
              path,
              limits,
              false,
              name -> false,
              new PathEvents(events::add),
              new EndTolerance(.01, Math.toRadians(2)));
      motion.tick();
      assertTrue(events.isEmpty());
      pose.set(new Pose2d(.1, 0, Rotation2d.ZERO));
      motion.tick();
      assertEquals(List.of("root"), events);
      motion.tick();
      assertFalse(motion.isFinished());
      assertTrue(output.get().robotRelativeSpeeds().vx > 0);
      pose.set(goal);
      motion.tick();
      assertTrue(motion.isFinished());
    }

    @Test
    void cannotSkipFirstFreeWaypointInsideBlockedCell() {
      pose.set(new Pose2d(.04, 0, Rotation2d.ZERO));
      Pathfinding.setDynamicObstacles(
          List.of(Pair.of(Translation2d.ZERO, Translation2d.ZERO)), pose.get().getTranslation());
      // The nearest free cell center is already within the default 10 cm tolerance.
      var motion = drive.pathfind(new Pose2d(.1, 0, Rotation2d.ZERO), limits);
      motion.tick();
      assertFalse(motion.isFinished());
      assertTrue(output.get().robotRelativeSpeeds().vx > 0);
      pose.set(new Pose2d(.1, 0, Rotation2d.ZERO));
      motion.tick();
      assertTrue(motion.isFinished());
    }
  }

  @Test
  void optionalLinearAccelerationLimitsBothSpeedingUpAndBraking() {
    var robot = config(500, 1.2);
    var generator = new SwerveSetpointGenerator(robot, 20 * Math.PI);
    var request = new ChassisVelocities(2, 0, 0);
    var first = generator.generateSetpoint(atRest(robot), request, 1.0, DT, 12);
    assertEquals(DT, first.robotRelativeSpeeds().vx, 1e-9);
    var second =
        generator.generateSetpoint(
            first, request, MetersPerSecondPerSecond.of(1), Seconds.of(DT), Volts.of(12));
    assertEquals(2 * DT, second.robotRelativeSpeeds().vx, 1e-9);
    var braking = generator.generateSetpoint(second, new ChassisVelocities(), 1.0, DT, 12);
    assertEquals(DT, braking.robotRelativeSpeeds().vx, 1e-9);
    assertThrows(
        IllegalArgumentException.class,
        () -> generator.generateSetpoint(first, request, -1.0, DT, 12));
    assertThrows(
        IllegalArgumentException.class,
        () -> generator.generateSetpoint(first, request, Double.NaN, DT, 12));
  }

  @Test
  void optionalAccelerationCapsTheVelocityVectorWithoutBlockingRotation() {
    var robot = config(500, 1.2);
    var generator = new SwerveSetpointGenerator(robot, 20 * Math.PI);
    var request = new ChassisVelocities(2, 1, 2);
    var previous = atRest(robot);
    for (int i = 0; i < 200; ++i) {
      var next = generator.generateSetpoint(previous, request, 1.0, DT, 12);
      var before = previous.robotRelativeSpeeds();
      var after = next.robotRelativeSpeeds();
      assertTrue(Math.hypot(after.vx - before.vx, after.vy - before.vy) <= DT + 1e-9);
      previous = next;
    }
    var target = request.discretize(DT);
    assertEquals(target.vx, previous.robotRelativeSpeeds().vx, 1e-9);
    assertEquals(target.vy, previous.robotRelativeSpeeds().vy, 1e-9);
    assertEquals(target.omega, previous.robotRelativeSpeeds().omega, 1e-9);
    var spin = atRest(robot);
    // Allow the modules to steer into position before requiring angular motion.
    for (int i = 0; i < 3; ++i) {
      spin = generator.generateSetpoint(spin, request, 0.0, DT, 12);
    }
    assertEquals(0, Math.hypot(spin.robotRelativeSpeeds().vx, spin.robotRelativeSpeeds().vy), 1e-9);
    assertTrue(spin.robotRelativeSpeeds().omega > 0);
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
  void pathfindingCapsASpeedRequestedByACustomPlanner() {
    var robot = config(500, 1.2);
    var latest = new AtomicReference<>(atRest(robot));
    var target = new Pose2d(2, 0, Rotation2d.ZERO);
    var path =
        PathPlannerPath.fromWaypoints(
            List.of(
                Waypoint.pose(
                    target.getTranslation(), target.getRotation(), new PathConstraints(2, 3, 4))));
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
      var limits = new PathConstraints(.05, 3, 4);
      drive.pathfind(target, limits).tick();
      assertEquals(.05, latest.get().robotRelativeSpeeds().vx, 1e-9);
      drive.pathfindThenFollow(path, limits, false, name -> false, event -> {}).tick();
      assertEquals(.05, latest.get().robotRelativeSpeeds().vx, 1e-9);
    } finally {
      Pathfinding.setPathfinder(null);
    }
  }
}
