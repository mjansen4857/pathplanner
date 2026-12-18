package com.pathplanner.lib.commands;

import com.pathplanner.lib.auto.AutoBindings;
import com.pathplanner.lib.config.SwerveDriveConfig;
import com.pathplanner.lib.graph.AutoGraph;
import com.pathplanner.lib.graph.AutoRunner;
import com.pathplanner.lib.path.PathPlannerPath;
import java.io.IOException;
import java.util.Map;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Subsystem;

/** An executable GUI auto graph with one active composed child at a time. */
public final class PathPlannerAuto extends Command {
  private final SwerveDriveConfig drive;
  private final AutoBindings bindings;
  private final AutoGraph graph;
  private final Map<String, PathPlannerPath> paths;
  private final boolean resetOdometry;
  private final Subsystem[] driveRequirements;
  private AutoRunner runner;
  private Command child;
  private boolean flipped;

  /** Resolves the graph and its registrations before the auto can be scheduled. */
  public PathPlannerAuto(
      String name,
      AutoGraph graph,
      SwerveDriveConfig drive,
      AutoBindings bindings,
      boolean resetOdometry,
      Subsystem... driveRequirements)
      throws IOException {
    this.graph = graph;
    this.drive = drive;
    this.bindings = bindings;
    this.paths = bindings.loadPaths(graph);
    this.resetOdometry = resetOdometry;
    this.driveRequirements = driveRequirements.clone();
    setName(name);
    if (resetOdometry && graph.startingPoseInitialized()) {
      addRequirements(driveRequirements);
    }
    for (var node : graph.nodes()) {
      if (node.type() == AutoGraph.Type.EXTERNAL) {
        addRequirements(bindings.requirements(node.name()));
      } else {
        addRequirements(driveRequirements);
      }
    }
  }

  @Override
  public void initialize() {
    flipped = drive.shouldFlip();
    if (resetOdometry && graph.startingPoseInitialized()) {
      drive.resetOdometry(graph.startingPose(), flipped);
    }
    runner = new AutoRunner(graph, bindings::condition, bindings::pulse, new Children());
    bindings.withEvents(runner::start);
  }

  private final class Children implements AutoRunner.Actions {
    @Override
    public void start(AutoGraph.AutoNode node) {
      Command next;
      if (node.type() == AutoGraph.Type.EXTERNAL) {
        next = bindings.getCommand(node.name());
        if (!bindings.requirements(node.name()).containsAll(next.getRequirements())
            || !getRequirements().containsAll(next.getRequirements())) {
          throw new IllegalArgumentException("Undeclared subsystem for " + node.name());
        }
      } else {
        next =
            new FollowPathCommand(
                () ->
                    drive.follow(
                        paths.get(node.name()),
                        flipped,
                        bindings::condition,
                        bindings.pathEvents()),
                bindings,
                driveRequirements);
      }
      CommandScheduler.getInstance().registerComposedCommands(next);
      child = next;
      child.initialize();
    }

    @Override
    public boolean isFinished() {
      return child == null || child.isFinished();
    }

    @Override
    public void end(boolean interrupted) {
      if (child != null) {
        var ended = child;
        child = null;
        ended.end(interrupted);
      }
    }
  }

  @Override
  public void execute() {
    bindings.withEvents(
        () -> {
          if (child != null) {
            child.execute();
          }
          runner.advance();
        });
  }

  @Override
  public boolean isFinished() {
    return runner.isFinished();
  }

  @Override
  public void end(boolean interrupted) {
    if (interrupted) {
      runner.interrupt();
    }
  }
}
