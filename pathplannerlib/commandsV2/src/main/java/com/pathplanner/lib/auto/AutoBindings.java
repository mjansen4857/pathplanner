package com.pathplanner.lib.auto;

import com.pathplanner.lib.graph.GraphBindings;
import java.util.HashMap;
import java.util.Map;
import java.util.Set;
import java.util.function.Supplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.button.Trigger;

/** An independent set of external commands, conditions and event trigger bindings. */
public final class AutoBindings extends GraphBindings<Command> {
  private final Map<String, Set<Subsystem>> requirements = new HashMap<>();

  /** Registers a factory and the subsystems its command may use. */
  public void registerCommand(
      String name, Supplier<? extends Command> factory, Subsystem... required) {
    var declared = Set.of(required);
    putCommand(name, factory);
    requirements.put(name, declared);
  }

  /** Returns the declared subsystems for an external command. */
  public Set<Subsystem> requirements(String name) {
    return requirements.getOrDefault(name, Set.of());
  }

  /** A trigger held by active waypoints and pulsed by branch markers and auto events. */
  public Trigger event(String name) {
    requireName(name);
    return new Trigger(events, () -> eventActive(name));
  }
}
