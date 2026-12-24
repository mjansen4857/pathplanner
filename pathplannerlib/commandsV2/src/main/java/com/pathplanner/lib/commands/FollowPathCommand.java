package com.pathplanner.lib.commands;

import com.pathplanner.lib.auto.AutoBindings;
import com.pathplanner.lib.config.SwerveDriveConfig;
import java.util.Objects;
import java.util.function.Supplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;

/** Runs a path-following or pathfinding motion using the Commands V2 lifecycle. */
public final class FollowPathCommand extends Command {
  private final Supplier<SwerveDriveConfig.Motion> start;
  private final AutoBindings bindings;
  private SwerveDriveConfig.Motion motion;

  /** Creates a command that starts a fresh motion each time it is scheduled. */
  public FollowPathCommand(
      Supplier<SwerveDriveConfig.Motion> start,
      AutoBindings bindings,
      Subsystem... driveRequirements) {
    this.start = Objects.requireNonNull(start);
    this.bindings = Objects.requireNonNull(bindings);
    addRequirements(driveRequirements);
  }

  @Override
  public void initialize() {
    bindings.withEvents(() -> motion = start.get());
  }

  @Override
  public void execute() {
    bindings.withEvents(motion::tick);
  }

  @Override
  public boolean isFinished() {
    return motion.isFinished();
  }

  @Override
  public void end(boolean interrupted) {
    motion.stop();
  }
}
