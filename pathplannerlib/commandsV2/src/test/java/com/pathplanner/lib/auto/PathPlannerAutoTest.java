package com.pathplanner.lib.auto;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.config.SwerveDriveConfig;
import com.pathplanner.lib.graph.AutoGraph;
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

class PathPlannerAutoTest {
  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void interruptionWaitingAndReuseUseOnlyTheSuppliedRegistry() throws Exception {
    var bindings = new NamedCommands();
    var unrelated = new NamedCommands();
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
                new AutoGraph.Node("a", AutoGraph.Type.EXTERNAL, "Collect", List.of("Collect")),
                new AutoGraph.Node("b", AutoGraph.Type.EXTERNAL, "Score", List.of())),
            List.of(new AutoGraph.Branch("move", "a", "b", "Ready", List.of())),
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
            new ModuleConfig(.05, 1, DCMotor.getNEO(1), 40, 0),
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
  void rootEventMayImmediatelyInterruptTheAutoDuringScheduling() throws Exception {
    var bindings = new NamedCommands();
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
            List.of(new AutoGraph.Node("a", AutoGraph.Type.EXTERNAL, "Hold", List.of("override"))),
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
}
