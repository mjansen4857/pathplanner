package com.pathplanner.lib.graph;

import java.util.Objects;
import java.util.function.Consumer;
import java.util.function.Predicate;

/** Scheduler-independent auto traversal. The auto command owns and executes the active child. */
public final class AutoRunner {
  public interface Actions {
    void start(AutoGraph.AutoNode node);

    boolean isFinished();

    void end(boolean interrupted);
  }

  private final AutoGraph graph;
  private final Predicate<String> condition;
  private final Consumer<String> event;
  private final Actions actions;
  private AutoGraph.AutoNode current;
  private boolean childRunning;
  private boolean finished;

  public AutoRunner(
      AutoGraph graph, Predicate<String> condition, Consumer<String> event, Actions actions) {
    this.graph = Objects.requireNonNull(graph);
    this.condition = Objects.requireNonNull(condition);
    this.event = Objects.requireNonNull(event);
    this.actions = Objects.requireNonNull(actions);
  }

  public void start() {
    interrupt();
    current = graph.root();
    finished = current == null;
    if (!finished) enter(current);
  }

  private void enter(AutoGraph.AutoNode node) {
    current = node;
    node.events().forEach(event);
    actions.start(node);
    childRunning = true;
  }

  /** Evaluate transitions after the scheduler has executed the current child for this tick. */
  public void advance() {
    if (current == null || finished) return;
    if (childRunning && actions.isFinished()) endChild(false);
    for (var edge : graph.outgoing(current.id())) {
      if (edge.onFinished() ? !childRunning : condition.test(edge.condition())) {
        if (childRunning) endChild(true);
        edge.events().forEach(event);
        enter(graph.node(edge.targetId()));
        return;
      }
    }
    finished = !childRunning && graph.outgoing(current.id()).isEmpty();
  }

  private void endChild(boolean interrupted) {
    childRunning = false;
    actions.end(interrupted);
  }

  public void interrupt() {
    if (childRunning) endChild(true);
    finished = true;
    current = null;
  }

  public boolean isFinished() {
    return finished;
  }

  public boolean isChildRunning() {
    return childRunning;
  }
}
