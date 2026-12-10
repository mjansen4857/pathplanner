package com.pathplanner.lib.commandsv3;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.config.SwerveDriveConfig;
import com.pathplanner.lib.graph.AutoGraph;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;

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
    var created = new AtomicInteger();
    var ready = new AtomicBoolean();
    bindings.registerCondition("Ready", ready::get);
    bindings.registerCommand(
        "Collect",
        () -> {
          created.incrementAndGet();
          return Command.noRequirements(
                  co -> {
                    while (true) {
                      co.yield();
                    }
                  })
              .whenCanceled(() -> trace.add("canceled"))
              .named("Collect");
        });
    bindings.registerCommand(
        "Score", () -> Command.noRequirements(co -> trace.add("score")).named("Score"));
    bindings
        .event("Collect")
        .onTrue(Command.noRequirements(co -> trace.add("pulse")).named("Marker"));

    var graph =
        new AutoGraph(
            List.of(
                new AutoGraph.Node("a", AutoGraph.Type.EXTERNAL, "Collect", List.of("Collect")),
                new AutoGraph.Node("b", AutoGraph.Type.EXTERNAL, "Score", List.of())),
            List.of(new AutoGraph.Branch("edge", "a", "b", "Ready", List.of())),
            Pose2d.ZERO,
            false);
    var config =
        new RobotConfig(
            50,
            4,
            new ModuleConfig(.05, 1, DCMotor.getNEO(1), 40, 0),
            new Translation2d(.3, .3),
            new Translation2d(.3, -.3),
            new Translation2d(-.3, .3),
            new Translation2d(-.3, -.3));
    var drive =
        new SwerveDriveConfig(
            config,
            60,
            () -> Pose2d.ZERO,
            p -> fail("Unexpected reset"),
            ChassisVelocities::new,
            () -> config.toSwerveModuleStates(new ChassisVelocities()),
            output -> fail("External nodes must not drive"),
            () -> false);
    var commands = new PathPlannerCommands(new Mechanism() {}, drive, bindings);
    var auto = commands.auto("Test", graph, false);
    scheduler.schedule(auto);
    scheduler.run();
    assertTrue(scheduler.isRunning(auto));
    assertEquals(1, created.get());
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
    assertEquals(2, created.get());
    assertEquals(List.of("pulse", "canceled", "score", "pulse", "canceled"), trace);
  }
}
