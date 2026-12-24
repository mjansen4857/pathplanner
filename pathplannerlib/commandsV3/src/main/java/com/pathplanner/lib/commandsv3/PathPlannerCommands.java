package com.pathplanner.lib.commandsv3;

import com.pathplanner.lib.config.SwerveDriveConfig;
import com.pathplanner.lib.graph.AutoGraph;
import com.pathplanner.lib.graph.AutoRunner;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.pathfinding.Pathfinding;
import java.io.IOException;
import java.util.Map;
import java.util.Objects;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;

/** Commands V3 graph commands. Schedule them on the scheduler supplied to the bindings. */
public final class PathPlannerCommands {
  private final SwerveDriveConfig drive;
  private final AutoBindings bindings;
  private final Mechanism drivetrain;

  /** Connects the swerve drive and its mechanism to a set of named bindings. */
  public PathPlannerCommands(SwerveDriveConfig drive, AutoBindings bindings, Mechanism drivetrain) {
    this.drive = Objects.requireNonNull(drive);
    this.bindings = Objects.requireNonNull(bindings);
    this.drivetrain = Objects.requireNonNull(drivetrain);
  }

  /** Follows a path using the motion limits on each waypoint. */
  public Command followPath(PathPlannerPath path) {
    bindings.validateConditions(path.conditionNames());
    return motion(
        "Follow path",
        () -> drive.follow(path, drive.shouldFlip(), bindings::condition, bindings.pathEvents()));
  }

  /** Pathfinds to an absolute field pose with the specified motion limits. */
  public Command pathfindToPose(Pose2d target, PathConstraints constraints) {
    return pathfindToPose(target, constraints, null);
  }

  /** Pathfinds with motion limits and an ending tolerance that applies across replans. */
  public Command pathfindToPose(
      Pose2d target, PathConstraints constraints, EndTolerance tolerance) {
    Objects.requireNonNull(constraints, "constraints");
    Pathfinding.ensureInitialized();
    return motion("Pathfind to pose", () -> drive.pathfind(target, constraints, tolerance));
  }

  /** Pathfinds with the supplied limits, then follows the path using its waypoint limits. */
  public Command pathfindThenFollowPath(PathPlannerPath path, PathConstraints constraints) {
    return pathfindThenFollowPath(path, constraints, null);
  }

  /** Applies the supplied limits and ending tolerance only to the pathfinding approach. */
  public Command pathfindThenFollowPath(
      PathPlannerPath path, PathConstraints constraints, EndTolerance tolerance) {
    Objects.requireNonNull(constraints, "constraints");
    Pathfinding.ensureInitialized();
    bindings.validateConditions(path.conditionNames());
    return motion(
        "Pathfind then follow",
        () ->
            drive.pathfindThenFollow(
                path,
                constraints,
                drive.shouldFlip(),
                bindings::condition,
                bindings.pathEvents(),
                tolerance));
  }

  private Command motion(String name, Supplier<SwerveDriveConfig.Motion> start) {
    class Run {
      SwerveDriveConfig.Motion active;

      void execute(Coroutine co) {
        bindings.withEvents(() -> active = start.get());
        while (active != null && !active.isFinished()) {
          bindings.withEvents(active::tick);
          if (active != null && !active.isFinished()) {
            co.yield();
          }
        }
      }

      void stop() {
        if (active != null) {
          var ended = active;
          active = null;
          ended.stop();
        }
      }
    }
    var run = new Run();
    return Command.requiring(drivetrain).executing(run::execute).whenExited(run::stop).named(name);
  }

  /** Loads an auto that starts from the robot's live odometry. */
  public Command auto(String name) throws IOException {
    return auto(name, AutoGraph.fromAutoFile(name), false);
  }

  /** Loads an auto with an explicit opt-in for resetting initialized authored odometry. */
  public Command auto(String name, boolean resetOdometry) throws IOException {
    return auto(name, AutoGraph.fromAutoFile(name), resetOdometry);
  }

  /** Constructs a runnable auto from an already-loaded graph. */
  public Command auto(String name, AutoGraph graph, boolean resetOdometry) throws IOException {
    var paths = bindings.loadPaths(graph);
    return Command.noRequirements(
            co -> {
              boolean flipped = drive.shouldFlip();
              if (resetOdometry && graph.startingPoseInitialized()) {
                co.await(
                    Command.requiring(drivetrain)
                        .executing(ignored -> drive.resetOdometry(graph.startingPose(), flipped))
                        .named("Reset auto odometry"));
              }
              var children = new Children(co, paths, flipped);
              var runner = new AutoRunner(graph, bindings::condition, bindings::pulse, children);
              runner.start();
              while (!runner.isFinished()) {
                runner.advance();
                if (!runner.isFinished()) {
                  co.yield();
                }
              }
            })
        .named(name);
  }

  private final class Children implements AutoRunner.Actions {
    private final Coroutine co;
    private final Map<String, PathPlannerPath> paths;
    private final boolean flipped;
    private Command active;
    private int runId;

    Children(Coroutine co, Map<String, PathPlannerPath> paths, boolean flipped) {
      this.co = co;
      this.paths = paths;
      this.flipped = flipped;
    }

    @Override
    public void start(AutoGraph.AutoNode node) {
      active =
          node.type() == AutoGraph.Type.EXTERNAL
              ? bindings.getCommand(node.name())
              : motion(
                  node.name(),
                  () ->
                      drive.follow(
                          paths.get(node.name()),
                          flipped,
                          bindings::condition,
                          bindings.pathEvents()));
      co.fork(active);
      runId = bindings.scheduler().runId(active);
    }

    @Override
    public boolean isFinished() {
      return runId == 0 || bindings.scheduler().runId(active) != runId;
    }

    @Override
    public void end(boolean interrupted) {
      if (interrupted && !isFinished()) {
        bindings.scheduler().cancel(active);
      }
      active = null;
      runId = 0;
    }
  }
}
