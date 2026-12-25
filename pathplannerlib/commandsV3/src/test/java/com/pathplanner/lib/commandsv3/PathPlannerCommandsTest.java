package com.pathplanner.lib.commandsv3;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.config.SwerveDriveConfig;
import com.pathplanner.lib.graph.AutoGraph;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.path.PathPlannerPath.PathNode;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Consumer;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.util.Pair;

class PathPlannerCommandsTest {
  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void coroutineHandoffsEventsAndCancellationUseNativeChildren() throws Exception {
    var scheduler = Scheduler.createIndependentScheduler();
    var bindings = new AutoBindings(scheduler);
    var trace = new ArrayList<String>();
    var starts = new AtomicInteger();
    var ready = new AtomicBoolean();
    bindings.registerCondition("Ready", ready::get);
    bindings.registerCommand(
        Command.noRequirements(
                co -> {
                  starts.incrementAndGet();
                  while (true) co.yield();
                })
            .whenCanceled(() -> trace.add("canceled"))
            .named("Collect"));
    bindings.registerCommand(
        "Score", () -> Command.noRequirements(co -> trace.add("score")).named("Score"));
    bindings
        .event("Collect")
        .onTrue(Command.noRequirements(co -> trace.add("pulse")).named("Marker"));

    var graph =
        new AutoGraph(
            List.of(
                new AutoGraph.AutoNode("a", AutoGraph.Type.EXTERNAL, "Collect", List.of("Collect")),
                new AutoGraph.AutoNode("b", AutoGraph.Type.EXTERNAL, "Score", List.of())),
            List.of(new AutoGraph.AutoBranch("edge", "a", "b", "Ready", List.of())),
            Pose2d.ZERO,
            false);
    var drive =
        makeDrive(
            new AtomicReference<>(Pose2d.ZERO), output -> fail("External nodes must not drive"));
    var commands = new PathPlannerCommands(drive, bindings, new Mechanism() {});
    var auto = commands.auto("Test", graph, false);
    scheduler.schedule(auto);
    scheduler.run();
    assertTrue(scheduler.isRunning(auto));
    assertEquals(1, starts.get());
    ready.set(true);
    for (int i = 0; i < 4; i++) {
      scheduler.run();
    }
    assertFalse(scheduler.isScheduledOrRunning(auto));
    assertEquals(List.of("pulse", "canceled", "score"), trace);

    ready.set(false);
    scheduler.schedule(auto);
    scheduler.run();
    scheduler.cancel(auto);
    assertEquals(2, starts.get());
    assertEquals(List.of("pulse", "canceled", "score", "pulse", "canceled"), trace);
  }

  private static SwerveDriveConfig makeDrive(
      AtomicReference<Pose2d> pose, Consumer<SwerveSetpoint> output) {
    var config =
        new RobotConfig(
            50,
            4,
            new ModuleConfig(.05, 1, DCMotor.getNeo(1), 40, 0),
            new Translation2d(.3, .3),
            new Translation2d(.3, -.3),
            new Translation2d(-.3, .3),
            new Translation2d(-.3, -.3));
    return new SwerveDriveConfig(
        config,
        60,
        pose::get,
        p -> fail("Unexpected reset"),
        ChassisVelocities::new,
        () -> config.toSwerveModuleStates(new ChassisVelocities()),
        output,
        () -> false);
  }

  @Test
  void pathfindingCommandsRequireConstraintsAtConstruction() {
    var drive = makeDrive(new AtomicReference<>(Pose2d.ZERO), output -> {});
    var bindings = new AutoBindings(Scheduler.createIndependentScheduler());
    var commands = new PathPlannerCommands(drive, bindings, new Mechanism() {});
    var path = PathPlannerPath.startAt(PathNode.translation(1, 0)).build();
    assertThrows(NullPointerException.class, () -> commands.pathfindToPose(Pose2d.ZERO, null));
    assertThrows(NullPointerException.class, () -> commands.pathfindThenFollowPath(path, null));
  }

  @Test
  void shortMoveCanBeCanceledAndRescheduledAndStopsIfBlocked() {
    var scheduler = Scheduler.createIndependentScheduler();
    var bindings = new AutoBindings(scheduler);
    var pose = new AtomicReference<>(Pose2d.ZERO);
    var drivetrain =
        new Mechanism() {
          @Override
          public boolean controllableDuringDisabled() {
            return true;
          }
        };
    var output = new AtomicReference<SwerveSetpoint>();
    var commands = new PathPlannerCommands(makeDrive(pose, output::set), bindings, drivetrain);
    var target = new Pose2d(0.05, 0, Rotation2d.ZERO);
    var limits = new PathConstraints(1, 2, 2);
    var tolerance = new EndTolerance(0.01, Math.toRadians(2));
    try {
      var command = commands.pathfindToPose(target, limits, tolerance);
      scheduler.schedule(command);
      scheduler.run();
      assertTrue(scheduler.isRunning(command));
      scheduler.cancel(command);
      assertEquals(0.0, output.get().robotRelativeSpeeds().vx);

      scheduler.schedule(command);
      scheduler.run();
      pose.set(target);
      scheduler.run();
      assertFalse(scheduler.isScheduledOrRunning(command));

      pose.set(Pose2d.ZERO);
      Pathfinding.setDynamicObstacles(
          List.of(Pair.of(new Translation2d(-20, -20), new Translation2d(20, 20))),
          Translation2d.ZERO);
      var blocked = commands.pathfindToPose(target, limits, tolerance);
      scheduler.schedule(blocked);
      scheduler.run();
      assertFalse(scheduler.isScheduledOrRunning(blocked));
      assertEquals(0.0, output.get().robotRelativeSpeeds().vx);
    } finally {
      Pathfinding.setPathfinder(null);
    }
  }

  @Test
  void whileTrueTracksWaypointAcrossSchedulerTicksAndCancellation() {
    var scheduler = Scheduler.createIndependentScheduler();
    var bindings = new AutoBindings(scheduler);
    var pose = new AtomicReference<>(Pose2d.ZERO);
    var drivetrain =
        new Mechanism() {
          @Override
          public boolean controllableDuringDisabled() {
            return true;
          }
        };
    var builder = new PathPlannerCommands(makeDrive(pose, output -> {}), bindings, drivetrain);
    var path =
        PathPlannerPath.startAt(PathNode.translation(1, 0).withEventOnTarget("collect"))
            .withWaypoint(PathNode.translation(3, 0).withEventOnTarget("score"))
            .build();
    var collect = bindings.event("collect");
    var score = bindings.event("score");
    var collector =
        Command.noRequirements(
                co -> {
                  while (true) co.yield();
                })
            .named("Collector");
    collect.whileTrue(collector);
    var command = builder.followPath(path);
    scheduler.schedule(command);
    scheduler.run();
    scheduler.run();
    assertTrue(collect.getAsBoolean());
    assertTrue(scheduler.isRunning(collector));
    assertFalse(score.getAsBoolean());

    pose.set(new Pose2d(1, 0, Rotation2d.ZERO));
    scheduler.run();
    assertFalse(collect.getAsBoolean());
    assertFalse(scheduler.isScheduledOrRunning(collector));
    assertTrue(score.getAsBoolean());
    scheduler.cancel(command);
    assertFalse(score.getAsBoolean());

    scheduler.schedule(command);
    scheduler.run();
    pose.set(new Pose2d(3, 0, Rotation2d.ZERO));
    for (int i = 0; i < 3; i++) scheduler.run();
    assertFalse(scheduler.isScheduledOrRunning(command));
    assertFalse(collect.getAsBoolean());
    assertFalse(score.getAsBoolean());
  }
}
