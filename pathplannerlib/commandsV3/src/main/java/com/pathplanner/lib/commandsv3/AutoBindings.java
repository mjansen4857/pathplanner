package com.pathplanner.lib.commandsv3;

import com.pathplanner.lib.graph.GraphBindings;
import java.util.Objects;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;

/** External commands, live conditions and event triggers for a Commands V3 auto. */
public final class AutoBindings extends GraphBindings<Command> {
  private final Scheduler scheduler;

  /** Uses WPILib's default scheduler. */
  public AutoBindings() {
    this(Scheduler.getDefault());
  }

  /** Uses the supplied scheduler for event triggers and auto children. */
  public AutoBindings(Scheduler scheduler) {
    this.scheduler = Objects.requireNonNull(scheduler);
  }

  /** Registers a reusable external command under its WPILib name. */
  public void registerCommand(Command command) {
    putCommand(command.name(), () -> command);
  }

  /** Associates an external node name with a factory called each time the node starts. */
  public void registerCommand(String name, Supplier<? extends Command> factory) {
    putCommand(name, factory);
  }

  /** A trigger held by active waypoints and pulsed by branch markers and auto events. */
  public Trigger event(String name) {
    requireName(name);
    return new Trigger(scheduler, events, () -> eventActive(name));
  }

  Scheduler scheduler() {
    return scheduler;
  }
}
