package com.pathplanner.lib.auto;

import com.pathplanner.lib.graph.GraphBindings;
import java.util.ArrayDeque;
import java.util.HashMap;
import java.util.Map;
import java.util.Set;
import java.util.function.Supplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.button.Trigger;
import org.wpilib.event.EventLoop;

/** An independent set of external commands, conditions and event trigger bindings. */
public final class NamedCommands extends GraphBindings<Command> {
  private final Map<String, Set<Subsystem>> requirements = new HashMap<>();
  private final EventLoop events = new EventLoop();
  private final ArrayDeque<String> pending = new ArrayDeque<>();
  private boolean updating;
  private String currentEvent;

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

  /** A one-shot event trigger. Bind its rising edge with onTrue. */
  public Trigger event(String name) {
    requireName(name);
    return new Trigger(events, () -> name.equals(currentEvent));
  }

  /** Delivers one occurrence and rearms rising edges before returning. */
  public void pulse(String name) {
    withEvents(() -> pending.addLast(name));
  }

  /**
   * Delivers events in order once the command has installed its current child and motion state. A
   * trigger may synchronously schedule a conflicting command and interrupt its emitter.
   */
  public void withEvents(Runnable update) {
    if (updating) {
      update.run();
      return;
    }
    updating = true;
    try {
      update.run();
      while (!pending.isEmpty()) {
        currentEvent = pending.removeFirst();
        events.poll();
        currentEvent = null;
        events.poll();
      }
    } finally {
      currentEvent = null;
      pending.clear();
      updating = false;
    }
  }
}
