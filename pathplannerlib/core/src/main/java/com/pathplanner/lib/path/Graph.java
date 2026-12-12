package com.pathplanner.lib.path;

import java.util.*;

/** Immutable indexed DAG. Outgoing edges retain their authored order, including parallel edges. */
public class Graph<N extends Graph.Vertex, B extends Graph.Edge> {
  public interface Vertex {
    String id();
  }

  public interface Edge {
    String id();

    String sourceId();

    String targetId();
  }

  private final List<N> nodes;
  private final List<B> branches;
  private final Map<String, N> byId = new HashMap<>();
  private final Map<String, List<B>> outgoing = new HashMap<>();
  private final N root;
  protected final List<N> topologicalOrder;

  protected Graph(List<N> nodes, List<B> branches, boolean allowEmpty) {
    this.nodes = List.copyOf(nodes);
    this.branches = List.copyOf(branches);
    Set<String> ids = new HashSet<>();
    Map<String, Integer> incoming = new HashMap<>();
    for (N node : this.nodes) {
      addId(ids, node.id());
      byId.put(node.id(), node);
      incoming.put(node.id(), 0);
      outgoing.put(node.id(), new ArrayList<>());
    }
    for (B edge : this.branches) {
      addId(ids, edge.id());
      if (!byId.containsKey(edge.sourceId()) || !byId.containsKey(edge.targetId())) {
        throw new IllegalArgumentException("Branch " + edge.id() + " references an unknown node");
      }
      outgoing.get(edge.sourceId()).add(edge);
      incoming.merge(edge.targetId(), 1, Integer::sum);
    }
    outgoing.replaceAll((id, edges) -> List.copyOf(edges));
    var queue = new ArrayDeque<N>();
    for (N node : this.nodes) {
      if (incoming.get(node.id()) == 0) queue.add(node);
    }
    if (!(allowEmpty && nodes.isEmpty()) && queue.size() != 1) {
      throw new IllegalArgumentException("Executable graph must have exactly one root");
    }
    root = queue.peek();
    var ordered = new ArrayList<N>(nodes.size());
    while (!queue.isEmpty()) {
      N node = queue.remove();
      ordered.add(node);
      for (B edge : outgoing.get(node.id())) {
        if (incoming.merge(edge.targetId(), -1, Integer::sum) == 0) {
          queue.add(byId.get(edge.targetId()));
        }
      }
    }
    if (ordered.size() != nodes.size())
      throw new IllegalArgumentException("Graph contains a cycle");
    topologicalOrder = List.copyOf(ordered);
  }

  private static void addId(Set<String> ids, String id) {
    if (id == null || id.isBlank() || !ids.add(id)) {
      throw new IllegalArgumentException("Invalid or duplicate graph ID: " + id);
    }
  }

  /** Root of the executable graph, or null for an empty auto. */
  public N root() {
    return root;
  }

  public List<N> nodes() {
    return nodes;
  }

  public List<B> branches() {
    return branches;
  }

  public N node(String id) {
    return byId.get(id);
  }

  public List<B> outgoing(String nodeId) {
    return outgoing.getOrDefault(nodeId, List.of());
  }
}
