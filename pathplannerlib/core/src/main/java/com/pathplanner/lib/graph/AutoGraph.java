package com.pathplanner.lib.graph;

import static com.pathplanner.lib.path.GraphJson.*;

import com.pathplanner.lib.path.Graph;
import com.pathplanner.lib.path.GraphJson;
import java.io.IOException;
import java.nio.file.Path;
import java.util.*;
import java.util.stream.Collectors;
import org.json.simple.JSONObject;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Filesystem;

/** Immutable graph of path and external-command nodes, with its authored starting pose. */
public final class AutoGraph extends Graph<AutoGraph.Node, AutoGraph.Branch> {
  public enum Type {
    PATH,
    EXTERNAL
  }

  public record Node(String id, Type type, String name, List<String> events)
      implements Graph.Vertex {
    public Node {
      Objects.requireNonNull(type);
      GraphJson.name(name, "path or external command");
      events = checkedNames(events);
    }
  }

  /**
   * A null condition selects the finished transition, otherwise the condition is evaluated live.
   */
  public record Branch(
      String id, String sourceId, String targetId, String condition, List<String> events)
      implements Graph.Edge {
    public Branch {
      if (condition != null) GraphJson.name(condition, "branch condition");
      events = checkedNames(events);
    }

    public boolean onFinished() {
      return condition == null;
    }
  }

  private final Pose2d startingPose;
  private final boolean startingPoseInitialized;

  public AutoGraph(
      List<Node> nodes,
      List<Branch> branches,
      Pose2d startingPose,
      boolean startingPoseInitialized) {
    super(nodes, branches, true);
    this.startingPose = Objects.requireNonNull(startingPose);
    finitePosition(startingPose.getTranslation());
    if (!Double.isFinite(startingPose.getRotation().getRadians())) {
      throw new IllegalArgumentException("Invalid starting pose rotation");
    }
    this.startingPoseInitialized = startingPoseInitialized;
    var finishedSources = new HashSet<String>();
    for (Branch edge : branches) {
      if (edge.onFinished() && !finishedSources.add(edge.sourceId())) {
        throw new IllegalArgumentException("Multiple finished transitions on " + edge.sourceId());
      }
    }
  }

  public Pose2d startingPose() {
    return startingPose;
  }

  public boolean startingPoseInitialized() {
    return startingPoseInitialized;
  }

  public Set<String> conditionNames() {
    return branches().stream()
        .map(Branch::condition)
        .filter(Objects::nonNull)
        .collect(Collectors.toUnmodifiableSet());
  }

  public static AutoGraph fromAutoFile(String name) throws IOException {
    return fromFile(
        Filesystem.getDeployDirectory()
            .toPath()
            .resolve("pathplanner/autos")
            .resolve(deployName(name) + ".auto"));
  }

  public static AutoGraph fromFile(Path file) throws IOException {
    return GraphJson.read(file, AutoGraph::fromJson);
  }

  public static AutoGraph fromJson(JSONObject file) {
    checkVersion(file);
    var nodes = new ArrayList<Node>();
    for (Object item : array(file, "nodes")) {
      var node = object(item, "auto node");
      Type type =
          switch (string(node, "type")) {
            case "path" -> Type.PATH;
            case "external" -> Type.EXTERNAL;
            default ->
                throw new IllegalArgumentException("Unknown auto node type " + node.get("type"));
          };
      nodes.add(
          new Node(
              string(node, "id"),
              type,
              string(node, type == Type.PATH ? "pathName" : "commandName"),
              names(node)));
    }
    var branches = new ArrayList<Branch>();
    for (Object item : array(file, "branches")) {
      var branch = object(item, "auto branch");
      var transition = object(branch.get("transition"), "transition");
      String condition =
          switch (string(transition, "type")) {
            case "finished" -> null;
            case "condition" -> string(transition, "conditionName");
            default ->
                throw new IllegalArgumentException(
                    "Unknown auto transition " + transition.get("type"));
          };
      branches.add(
          new Branch(
              string(branch, "id"),
              string(branch, "sourceId"),
              string(branch, "targetId"),
              condition,
              names(branch)));
    }
    var pose = object(file.get("startingPose"), "startingPose");
    if (!(file.get("startingPoseInitialized") instanceof Boolean initialized)) {
      throw new IllegalArgumentException("Expected boolean for startingPoseInitialized");
    }
    return new AutoGraph(
        nodes,
        branches,
        new Pose2d(position(pose, "position"), Rotation2d.fromRadians(number(pose, "rotation"))),
        initialized);
  }
}
