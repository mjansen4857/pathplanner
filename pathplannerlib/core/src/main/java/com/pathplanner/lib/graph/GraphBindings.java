package com.pathplanner.lib.graph;

import com.pathplanner.lib.controllers.PathEvents;
import com.pathplanner.lib.path.PathPlannerPath;
import java.io.IOException;
import java.util.ArrayDeque;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.wpilib.event.EventLoop;

/** Per-robot bindings for external auto nodes, branch conditions, and event triggers. */
public class GraphBindings<C> {
  private final Map<String, Supplier<? extends C>> commands = new HashMap<>();
  private final Map<String, BooleanSupplier> conditions = new HashMap<>();

  protected final EventLoop events = new EventLoop();
  private final ArrayDeque<Runnable> pending = new ArrayDeque<>();
  private final Map<String, Integer> waypointHolds = new HashMap<>();
  private final PathEvents pathEvents = new PathEvents(this::pulse, this::changeTarget);
  private boolean updating;
  private String currentPulse;

  /** Event sink shared by paths using these bindings. */
  public final PathEvents pathEvents() {
    return pathEvents;
  }

  protected final boolean eventActive(String name) {
    return name.equals(currentPulse) || waypointHolds.containsKey(name);
  }

  private void changeTarget(List<String> previous, List<String> next) {
    dispatch(
        () -> {
          for (var name : previous) {
            waypointHolds.compute(name, (key, count) -> count == 1 ? null : count - 1);
          }
          for (var name : next) waypointHolds.merge(name, 1, Integer::sum);
          events.poll();
        });
  }

  /** Delivers one marker or auto event occurrence. */
  public final void pulse(String name) {
    dispatch(
        () -> {
          currentPulse = name;
          try {
            events.poll();
          } finally {
            currentPulse = null;
            events.poll();
          }
        });
  }

  private void dispatch(Runnable change) {
    withEvents(() -> pending.addLast(change));
  }

  /** Dispatches trigger edges after the command has installed its motion or updated its child. */
  public final void withEvents(Runnable update) {
    if (updating) {
      update.run();
      return;
    }
    updating = true;
    try {
      update.run();
      while (!pending.isEmpty()) pending.removeFirst().run();
    } finally {
      pending.clear();
      updating = false;
    }
  }

  /** Registers a factory. It is invoked each time its external node starts. */
  protected final void putCommand(String name, Supplier<? extends C> factory) {
    commands.put(requireName(name), Objects.requireNonNull(factory));
  }

  /** Registers a predicate that is read on each traversal tick. */
  public final void registerCondition(String name, BooleanSupplier condition) {
    conditions.put(requireName(name), Objects.requireNonNull(condition));
  }

  /** Gets the external command for this activation of its node. */
  public final C getCommand(String name) {
    var factory = commands.get(name);
    if (factory == null) {
      throw new IllegalArgumentException("Unregistered external command: " + name);
    }
    return Objects.requireNonNull(factory.get(), "Factory returned null for " + name);
  }

  /** Evaluates a condition in this registry. */
  public final boolean condition(String name) {
    var supplier = conditions.get(name);
    if (supplier == null) {
      throw new IllegalArgumentException("Unregistered path condition: " + name);
    }
    return supplier.getAsBoolean();
  }

  /** Validates all branches before motion begins, including branches not yet selected. */
  public final void validateConditions(Set<String> names) {
    for (var name : names) {
      if (!conditions.containsKey(name)) {
        throw new IllegalArgumentException("Unregistered path condition: " + name);
      }
    }
  }

  /** Resolves the referenced deployment files and checks all external bindings. */
  public final Map<String, PathPlannerPath> loadPaths(AutoGraph graph) throws IOException {
    validateConditions(graph.conditionNames());
    Map<String, PathPlannerPath> paths = new LinkedHashMap<>();
    for (var node : graph.nodes()) {
      if (node.type() == AutoGraph.Type.EXTERNAL) {
        if (!commands.containsKey(node.name())) {
          throw new IllegalArgumentException("Unregistered external command: " + node.name());
        }
      } else if (!paths.containsKey(node.name())) {
        var path = PathPlannerPath.fromPathFile(node.name());
        validateConditions(path.conditionNames());
        paths.put(node.name(), path);
      }
    }
    return Map.copyOf(paths);
  }

  /** Checks a user-supplied registration or trigger name. */
  protected static String requireName(String name) {
    if (name == null || name.isBlank()) {
      throw new IllegalArgumentException("A binding must have a name");
    }
    return name;
  }
}
