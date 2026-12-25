package com.pathplanner.lib.path;

import com.pathplanner.lib.path.PathPlannerPath.*;
import java.util.*;

/** Builds a waypoint chain or a graph of chains. Only build() creates an executable path. */
public final class PathBuilder {
  private record Segment(
      PathNode from,
      PathNode to,
      DistanceTransition exitDistance,
      Transition transition,
      List<BranchEvent> events) {}

  private static final DistanceTransition DEFAULT_HANDOFF = new DistanceTransition(0.25);
  private final PathNode root;
  private final List<Segment> segments = new ArrayList<>();
  private int last = -1;

  PathBuilder(PathNode root) {
    this.root = Objects.requireNonNull(root);
  }

  public PathBuilder withWaypoint(PathNode waypoint) {
    return append(waypoint, null);
  }

  /** Appends a waypoint and sets its default outgoing handoff distance. */
  public PathBuilder withWaypoint(PathNode waypoint, double handoffMeters) {
    return append(waypoint, new DistanceTransition(handoffMeters));
  }

  private PathBuilder append(PathNode waypoint, DistanceTransition exitDistance) {
    var from = last < 0 ? root : segments.get(last).to();
    segments.add(
        new Segment(from, Objects.requireNonNull(waypoint), exitDistance, null, List.of()));
    last = segments.size() - 1;
    return this;
  }

  /** Adds a snapshot of another chain in priority order. The main chain keeps its current tail. */
  public PathBuilder withBranch(PathBuilder branch) {
    if (branch == this || branch.segments.isEmpty()) {
      throw new IllegalArgumentException("Expected a separate branch with a destination");
    }
    segments.addAll(branch.segments);
    return this;
  }

  private Segment lastSegment() {
    if (last < 0) throw new IllegalStateException("Add a destination before configuring a branch");
    return segments.get(last);
  }

  /** Selects the most recently appended segment when this live condition is true. */
  public PathBuilder withCondition(String name) {
    return setTransition(new ConditionTransition(name));
  }

  /** Selects the most recently appended segment at this distance from its source. */
  public PathBuilder withHandoffDistance(double meters) {
    return setTransition(new DistanceTransition(meters));
  }

  private PathBuilder setTransition(Transition transition) {
    var s = lastSegment();
    segments.set(last, new Segment(s.from(), s.to(), s.exitDistance(), transition, s.events()));
    return this;
  }

  /** Pulses a named event at a fraction in [0, 1] along the most recently appended segment. */
  public PathBuilder withEventAt(double fraction, String name) {
    var s = lastSegment();
    var events = new ArrayList<>(s.events());
    events.add(new BranchEvent(name, fraction));
    segments.set(
        last, new Segment(s.from(), s.to(), s.exitDistance(), s.transition(), List.copyOf(events)));
    return this;
  }

  public PathPlannerPath build() {
    var nodes = new LinkedHashMap<String, PathNode>();
    nodes.put(root.id(), root);
    var handoffs = new HashMap<String, DistanceTransition>();
    for (var s : segments) {
      addNode(nodes, s.from());
      addNode(nodes, s.to());
      if (s.exitDistance() != null) {
        var previous = handoffs.putIfAbsent(s.to().id(), s.exitDistance());
        if (previous != null && !previous.equals(s.exitDistance())) {
          throw new IllegalArgumentException("Conflicting handoff distances for " + s.to().id());
        }
      }
    }
    var edges = new ArrayList<PathBranch>();
    int edgeNumber = 0;
    for (var s : segments) {
      Transition transition =
          s.transition() != null
              ? s.transition()
              : handoffs.getOrDefault(s.from().id(), DEFAULT_HANDOFF);
      String id;
      do {
        id = "branch-" + edgeNumber++;
      } while (nodes.containsKey(id));
      edges.add(new PathBranch(id, s.from().id(), s.to().id(), transition, s.events()));
    }
    var path = new PathPlannerPath(List.copyOf(nodes.values()), edges);
    if (!path.root().id().equals(root.id()))
      throw new IllegalArgumentException("A branch leads into the start waypoint");
    return path;
  }

  private static void addNode(Map<String, PathNode> nodes, PathNode node) {
    var previous = nodes.putIfAbsent(node.id(), node);
    if (previous != null && !previous.equals(node)) {
      throw new IllegalArgumentException("Conflicting definitions for waypoint " + node.id());
    }
  }
}
