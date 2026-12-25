package com.pathplanner.lib.auto;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.config.SwerveDriveConfig;
import com.pathplanner.lib.graph.AutoGraph;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.path.PathPlannerPath.PathNode;
import com.pathplanner.lib.pathfinding.Pathfinding;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.util.Pair;

class PathPlannerAutoTest {
  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void interruptionWaitingAndReuseUseOnlyTheSuppliedRegistry() throws Exception {
    var bindings = new AutoBindings();
    var unrelated = new AutoBindings();
    unrelated.registerCommand(
        "Collect",
        () -> {
          throw new AssertionError();
        });
    var registered = new AtomicInteger();
    var ended = new ArrayList<Boolean>();
    var mayAdvance = new AtomicBoolean();
    bindings.registerCondition("Ready", mayAdvance::get);
    bindings.registerCommand(
        "Collect",
        () -> {
          registered.incrementAndGet();
          return Commands.run(() -> {}).finallyDo(ended::add);
        });
    var score = new AtomicInteger();
    bindings.registerCommand("Score", () -> Commands.runOnce(score::incrementAndGet));
    var graph =
        new AutoGraph(
            List.of(
                new AutoGraph.AutoNode("a", AutoGraph.Type.EXTERNAL, "Collect", List.of("Collect")),
                new AutoGraph.AutoNode("b", AutoGraph.Type.EXTERNAL, "Score", List.of())),
            List.of(new AutoGraph.AutoBranch("move", "a", "b", "Ready", List.of())),
            new Pose2d(1, 2, Rotation2d.ZERO),
            true);
    var pose = new AtomicReference<>(Pose2d.ZERO);
    var drive = makeDrive(pose);
    var auto = new PathPlannerAuto("Test", graph, drive, bindings, false);
    auto.initialize();
    auto.execute();
    assertEquals(1, registered.get());
    assertEquals(Pose2d.ZERO, pose.get());
    assertFalse(auto.isFinished());
    mayAdvance.set(true);
    auto.execute();
    auto.execute();
    assertTrue(auto.isFinished());
    assertEquals(1, score.get());
    assertEquals(List.of(true), ended);

    mayAdvance.set(false);
    auto.initialize();
    assertEquals(2, registered.get());
    auto.end(true);
    assertEquals(List.of(true, true), ended);

    var resetAuto = new PathPlannerAuto("Test reset", graph, drive, bindings, true);
    resetAuto.initialize();
    assertEquals(graph.startingPose(), pose.get());
    resetAuto.end(true);
    assertThrows(
        IllegalArgumentException.class,
        () -> new PathPlannerAuto("Unbound", graph, drive, unrelated, false));
  }

  private static SwerveDriveConfig makeDrive(AtomicReference<Pose2d> pose) {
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
        pose::set,
        ChassisVelocities::new,
        () -> config.toSwerveModuleStates(new ChassisVelocities()),
        p -> {},
        () -> false);
  }

  @Test
  void pathfindingCommandsRequireConstraintsAtConstruction() {
    var commands =
        new PathPlannerCommands(makeDrive(new AtomicReference<>(Pose2d.ZERO)), new AutoBindings());
    var path = PathPlannerPath.startAt(PathNode.translation(1, 0)).build();
    assertThrows(NullPointerException.class, () -> commands.pathfindToPose(Pose2d.ZERO, null));
    assertThrows(NullPointerException.class, () -> commands.pathfindThenFollowPath(path, null));
  }

  @Test
  void pathfindingToleranceAppliesOnlyToTheApproach() {
    var pose = new AtomicReference<>(Pose2d.ZERO);
    var bindings = new AutoBindings();
    var commands = new PathPlannerCommands(makeDrive(pose), bindings);
    var target = new Pose2d(0.05, 0, Rotation2d.ZERO);
    var limits = new PathConstraints(1, 2, 2);
    var tolerance = new EndTolerance(0.01, Math.toRadians(2));
    var entered = bindings.event("entered");
    var path =
        PathPlannerPath.startAt(PathNode.translation(0.05, 0).withEventOnTarget("entered"))
            .withWaypoint(PathNode.translation(0.5, 0))
            .build();
    try {
      var direct = commands.pathfindToPose(target, limits);
      direct.initialize();
      direct.execute();
      assertTrue(direct.isFinished());
      direct.end(false);

      var command = commands.pathfindThenFollowPath(path, limits, tolerance);
      command.initialize();
      command.execute();
      assertFalse(entered.getAsBoolean());
      pose.set(target);
      command.execute();
      assertTrue(entered.getAsBoolean());
      command.execute();
      assertFalse(entered.getAsBoolean());
      pose.set(new Pose2d(0.46, 0, Rotation2d.ZERO));
      command.execute();
      assertTrue(command.isFinished(), "The authored leaf keeps its 10 cm tolerance");
      command.end(false);
    } finally {
      Pathfinding.setPathfinder(null);
    }
  }

  @Test
  void noRouteEndsTheCommandWithoutStartingTheAuthoredPath() {
    var bindings = new AutoBindings();
    var commands = new PathPlannerCommands(makeDrive(new AtomicReference<>(Pose2d.ZERO)), bindings);
    var entered = bindings.event("entered");
    var path =
        PathPlannerPath.startAt(PathNode.translation(1, 0).withEventOnTarget("entered")).build();
    try {
      Pathfinding.ensureInitialized();
      Pathfinding.setDynamicObstacles(
          List.of(Pair.of(new Translation2d(-20, -20), new Translation2d(20, 20))),
          Translation2d.ZERO);
      var command = commands.pathfindThenFollowPath(path, new PathConstraints(1, 2, 2));
      command.initialize();
      command.execute();
      assertTrue(command.isFinished());
      assertFalse(entered.getAsBoolean());
      command.end(false);
    } finally {
      Pathfinding.setPathfinder(null);
    }
  }

  @Test
  void rootEventMayImmediatelyInterruptTheAutoDuringScheduling() throws Exception {
    var bindings = new AutoBindings();
    var arm = new Subsystem() {};
    var trace = new ArrayList<String>();
    var override = Commands.runOnce(() -> trace.add("override"), arm).ignoringDisable(true);
    bindings.registerCommand(
        "Hold",
        () -> Commands.startEnd(() -> trace.add("start"), () -> trace.add("stop"), arm),
        arm);
    bindings.event("override").onTrue(override);
    var graph =
        new AutoGraph(
            List.of(
                new AutoGraph.AutoNode("a", AutoGraph.Type.EXTERNAL, "Hold", List.of("override"))),
            List.of(),
            Pose2d.ZERO,
            false);
    var auto =
        new PathPlannerAuto(
                "Interrupt", graph, makeDrive(new AtomicReference<>(Pose2d.ZERO)), bindings, false)
            .ignoringDisable(true);
    CommandScheduler.getInstance().schedule(auto);
    assertEquals(List.of("start", "stop", "override"), trace);
    assertFalse(auto.isScheduled());
    override.cancel();
  }

  @Test
  void waypointLevelsFollowTheTargetAndReleaseOnEveryExit() {
    var bindings = new AutoBindings();
    var root = bindings.event("root");
    var shared = bindings.event("shared");
    var leaf = bindings.event("leaf");
    var pose = new AtomicReference<>(Pose2d.ZERO);
    var path =
        PathPlannerPath.startAt(
                PathNode.translation(1, 0).withEventOnTarget("root").withEventOnTarget("shared"))
            .withWaypoint(
                PathNode.translation(3, 0).withEventOnTarget("shared").withEventOnTarget("leaf"))
            .withEventAt(0.5, "marker")
            .build();
    var edges = new ArrayList<String>();
    shared.onTrue(Commands.runOnce(() -> edges.add("rise")).ignoringDisable(true));
    shared.onFalse(Commands.runOnce(() -> edges.add("fall")).ignoringDisable(true));
    bindings
        .event("marker")
        .onTrue(Commands.runOnce(() -> edges.add("marker")).ignoringDisable(true));
    var commands = new PathPlannerCommands(makeDrive(pose), bindings);
    var command = commands.followPath(path);
    command.initialize();
    command.execute();
    assertTrue(root.getAsBoolean());
    assertTrue(shared.getAsBoolean());
    assertFalse(leaf.getAsBoolean());
    CommandScheduler.getInstance().run();
    pose.set(new Pose2d(1, 0, Rotation2d.ZERO));
    command.execute();
    assertFalse(root.getAsBoolean());
    assertTrue(shared.getAsBoolean());
    assertTrue(leaf.getAsBoolean());
    pose.set(new Pose2d(2, 0, Rotation2d.ZERO));
    command.execute();
    assertFalse(bindings.event("marker").getAsBoolean());
    assertEquals(List.of("rise", "marker"), edges);
    pose.set(new Pose2d(3, 0, Rotation2d.ZERO));
    command.execute();
    assertTrue(command.isFinished());
    command.end(false);
    assertFalse(shared.getAsBoolean());
    assertFalse(leaf.getAsBoolean());
    assertEquals(List.of("rise", "marker", "fall"), edges);

    pose.set(Pose2d.ZERO);
    command.initialize();
    assertTrue(root.getAsBoolean());
    command.end(true);
    assertFalse(root.getAsBoolean());
    assertFalse(shared.getAsBoolean());
    CommandScheduler.getInstance().run();
  }
}
