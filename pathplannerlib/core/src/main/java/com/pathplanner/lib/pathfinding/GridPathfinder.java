package com.pathplanner.lib.pathfinding;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.path.PathPlannerPath.PathNode;
import com.pathplanner.lib.path.Waypoint;
import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Filesystem;
import org.wpilib.util.Pair;

/**
 * Single-threaded A* on the GUI navgrid. Submit updates and consume results on the robot thread.
 * Setters coalesce into one search when the latest request is consumed.
 */
public class GridPathfinder implements Pathfinder {
  // Pay the JVM's one-time graph class initialization cost during setup, before the first request.
  static {
    buildPath(
        List.of(Translation2d.ZERO, new Translation2d(1, 0)),
        new PathConstraints(1, 1, 1),
        Rotation2d.ZERO,
        EndTolerance.DEFAULT);
  }

  private final NavGrid grid;
  private Translation2d start;
  private Translation2d goal;
  private boolean pending;
  private Translation2d escapeTarget;

  /** Load the deployed navgrid, falling back to an empty field if it is absent or malformed. */
  public GridPathfinder() {
    this(new File(Filesystem.getDeployDirectory(), "pathplanner/navgrid.json"));
  }

  /** Load a specific navgrid. */
  public GridPathfinder(File file) {
    grid = new NavGrid(file);
  }

  @Override
  public void setStartPosition(Translation2d position) {
    start = position;
    pending = true;
  }

  @Override
  public void setGoalPosition(Translation2d position) {
    goal = position;
    pending = true;
  }

  @Override
  public void setDynamicObstacles(
      List<Pair<Translation2d, Translation2d>> obstacles, Translation2d currentRobotPos) {
    if (grid.setDynamicObstacles(obstacles)) setStartPosition(currentRobotPos);
  }

  @Override
  public boolean isNewPathAvailable() {
    return pending && start != null && goal != null;
  }

  @Override
  public PathPlannerPath getCurrentPath(PathConstraints constraints, Rotation2d heading) {
    return getPathUpdate(start, null, null, constraints, heading, null);
  }

  @Override
  public PathPlannerPath getPathUpdate(
      Translation2d position,
      PathPlannerPath active,
      PathNode target,
      PathConstraints constraints,
      Rotation2d heading,
      EndTolerance tolerance) {
    Objects.requireNonNull(constraints);
    if (!isNewPathAvailable()) return null;
    pending = false;
    var points = grid.findPath(position, goal);
    if (points.isEmpty()) return null;
    if (active != null
        && target != null
        && keepRoute(position, active, target, points, constraints, heading)) return active;

    escapeTarget = grid.blocked(position) ? points.getFirst() : null;
    return buildPath(points, constraints, heading, tolerance);
  }

  private static PathPlannerPath buildPath(
      List<Translation2d> points,
      PathConstraints constraints,
      Rotation2d heading,
      EndTolerance tolerance) {
    var waypoints = new ArrayList<Waypoint>(points.size());
    for (var point : points) waypoints.add(Waypoint.pose(point, heading, constraints));
    return PathPlannerPath.fromWaypoints(
        waypoints, tolerance == null ? EndTolerance.DEFAULT : tolerance);
  }

  // The generated graph is a chain in travel order. Never test obstacles behind the robot.
  private boolean keepRoute(
      Translation2d position,
      PathPlannerPath active,
      PathNode target,
      List<Translation2d> points,
      PathConstraints constraints,
      Rotation2d heading) {
    var nodes = active.nodes();
    var endPose = nodes.getLast().waypoint();
    if (endPose.type() != Waypoint.Type.POSE
        || !endPose.constraints().equals(constraints)
        || !endPose.position().equals(points.getLast())
        || !endPose.rotation().equals(heading)) return false;
    int index = nodes.indexOf(target);
    if (index < 0) return false;
    // Cross-track feedback can steer anywhere between the direct line and the old segment.
    var end = target.waypoint().position();
    var projected = position;
    if (index > 0) {
      var start = nodes.get(index - 1).waypoint().position();
      var line = end.minus(start);
      double lengthSquared = line.getX() * line.getX() + line.getY() * line.getY();
      if (lengthSquared > 0) {
        var offset = position.minus(start);
        double dot = offset.getX() * line.getX() + offset.getY() * line.getY();
        projected = start.plus(line.times(Math.clamp(dot / lengthSquared, 0, 1)));
      }
    }
    if (!grid.clearTriangle(position, projected, end)) return false;
    var previous = end;
    for (int i = index + 1; i < nodes.size(); ++i) {
      var next = nodes.get(i).waypoint().position();
      if (!grid.clear(previous, next)) return false;
      previous = next;
    }
    double remaining = position.getDistance(end) + active.distanceToEnd(target.id());
    double candidate = 0;
    for (int i = 1; i < points.size(); ++i)
      candidate += points.get(i - 1).getDistance(points.get(i));
    return remaining - candidate + 1e-9 < grid.cellSize();
  }

  @Override
  public boolean canAdvance(Translation2d position, Translation2d target, Translation2d next) {
    if (target.equals(escapeTarget) && grid.cell(position) != grid.cell(target)) return false;
    return grid.clear(position, next);
  }
}
