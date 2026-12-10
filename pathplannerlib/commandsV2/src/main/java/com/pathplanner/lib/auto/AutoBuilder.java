package com.pathplanner.lib.auto;

import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.SwerveDriveConfig;
import com.pathplanner.lib.graph.AutoGraph;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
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
public final class AutoBuilder {
  private final SwerveDriveConfig drive;
  private final NamedCommands bindings;
  private final Subsystem[] requirements;

  /** Configures a builder. All returned driving commands require the specified subsystems. */
  public AutoBuilder(
      SwerveDriveConfig drive, NamedCommands bindings, Subsystem... driveRequirements) {
    this.drive = Objects.requireNonNull(drive);
    this.bindings = Objects.requireNonNull(bindings);
    this.requirements = driveRequirements.clone();
  }

  /** Configures a builder for the drivetrain and its default bindings. */
  public static AutoBuilder configure(
      SwerveDriveConfig drive, NamedCommands bindings, Subsystem... driveRequirements) {
    return new AutoBuilder(drive, bindings, driveRequirements);
  }

  /** Reuses this drivetrain configuration with an independent registry for a different auto. */
  public AutoBuilder withBindings(NamedCommands alternate) {
    return new AutoBuilder(drive, alternate, requirements);
  }

  /** Follows a path from the robot's measured pose. */
  public Command followPath(PathPlannerPath path) {
    bindings.validateConditions(path.conditionNames());
    return new FollowPathCommand(
        () -> drive.follow(path, drive.shouldFlip(), bindings::condition, bindings::pulse),
        bindings,
        requirements);
  }

  /** Pathfinds to an absolute field pose. */
  public Command pathfindToPose(Pose2d target, PathConstraints constraints) {
    return new FollowPathCommand(() -> drive.pathfind(target, constraints), bindings, requirements);
  }

  /** Pathfinds to a path's starting pose and then follows it. */
  public Command pathfindThenFollowPath(PathPlannerPath path, PathConstraints constraints) {
    bindings.validateConditions(path.conditionNames());
    return new FollowPathCommand(
        () ->
            drive.pathfindThenFollow(
                path, constraints, drive.shouldFlip(), bindings::condition, bindings::pulse),
        bindings,
        requirements);
  }

  /** Loads an auto using the robot's live odometry. */
  public PathPlannerAuto buildAuto(String name) throws IOException {
    return buildAuto(name, false);
  }

  /** Loads an auto, optionally resetting to its initialized GUI starting pose on schedule. */
  public PathPlannerAuto buildAuto(String name, boolean resetOdometry) throws IOException {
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
      var auto = buildAuto(name, resetOdometry);
      if (name.equals(defaultAuto)) {
        chooser.addDefault(name, auto);
      } else {
        chooser.add(name, auto);
      }
    }
    return chooser;
  }
}
