package com.pathplanner.lib.auto;

import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.SwerveDriveConfig;
import com.pathplanner.lib.graph.AutoGraph;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.pathfinding.Pathfinding;
import java.io.IOException;
import java.nio.file.Files;
import java.util.List;
import java.util.Objects;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Filesystem;
import org.wpilib.tunable.Selectable;

/** Builds commands for one drivetrain and a caller-selected set of named bindings. */
public final class PathPlannerCommands {
  private final SwerveDriveConfig drive;
  private final AutoBindings bindings;
  private final Subsystem[] requirements;

  /** Configures a builder. All returned driving commands require the specified subsystems. */
  public PathPlannerCommands(
      SwerveDriveConfig drive, AutoBindings bindings, Subsystem... driveRequirements) {
    this.drive = Objects.requireNonNull(drive);
    this.bindings = Objects.requireNonNull(bindings);
    this.requirements = driveRequirements.clone();
  }

  /** Configures a builder for the drivetrain and its default bindings. */
  public static PathPlannerCommands configure(
      SwerveDriveConfig drive, AutoBindings bindings, Subsystem... driveRequirements) {
    return new PathPlannerCommands(drive, bindings, driveRequirements);
  }

  /** Reuses this drivetrain configuration with an independent registry for a different auto. */
  public PathPlannerCommands withBindings(AutoBindings alternate) {
    return new PathPlannerCommands(drive, alternate, requirements);
  }

  /** Follows a path using the motion limits on each waypoint. */
  public Command followPath(PathPlannerPath path) {
    bindings.validateConditions(path.conditionNames());
    return new FollowPathCommand(
        () -> drive.follow(path, drive.shouldFlip(), bindings::condition, bindings.pathEvents()),
        bindings,
        requirements);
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
    return new FollowPathCommand(
        () -> drive.pathfind(target, constraints, tolerance), bindings, requirements);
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
    return new FollowPathCommand(
        () ->
            drive.pathfindThenFollow(
                path,
                constraints,
                drive.shouldFlip(),
                bindings::condition,
                bindings.pathEvents(),
                tolerance),
        bindings,
        requirements);
  }

  /** Loads an auto using the robot's live odometry. */
  public PathPlannerAuto auto(String name) throws IOException {
    return auto(name, false);
  }

  /** Loads an auto, optionally resetting to its initialized GUI starting pose on schedule. */
  public PathPlannerAuto auto(String name, boolean resetOdometry) throws IOException {
    return new PathPlannerAuto(
        name, AutoGraph.fromAutoFile(name), drive, bindings, resetOdometry, requirements);
  }

  /** Lists deployed GUI graph autos in display order. */
  public static List<String> getAllAutoNames() throws IOException {
    var dir = Filesystem.getDeployDirectory().toPath().resolve("pathplanner/autos");
    if (!Files.isDirectory(dir)) {
      return List.of();
    }
    try (var files = Files.list(dir)) {
      return files
          .filter(Files::isRegularFile)
          .map(file -> file.getFileName().toString())
          .filter(name -> name.endsWith(".auto"))
          .map(name -> name.substring(0, name.length() - 5))
          .sorted()
          .toList();
    }
  }

  /** Builds a chooser that defaults to no autonomous command. */
  public Selectable<Command> buildAutoChooser() throws IOException {
    return buildAutoChooser("", false);
  }

  /** Builds a chooser using the given default auto and odometry policy. */
  public Selectable<Command> buildAutoChooser(String defaultAuto, boolean resetOdometry)
      throws IOException {
    var chooser = new Selectable<Command>();
    var names = getAllAutoNames();
    if (names.contains(defaultAuto)) {
      chooser.add("None", Commands.none());
    } else {
      chooser.addDefault("None", Commands.none());
    }
    for (var name : names) {
      var command = auto(name, resetOdometry);
      if (name.equals(defaultAuto)) {
        chooser.addDefault(name, command);
      } else {
        chooser.add(name, command);
      }
    }
    return chooser;
  }
}
