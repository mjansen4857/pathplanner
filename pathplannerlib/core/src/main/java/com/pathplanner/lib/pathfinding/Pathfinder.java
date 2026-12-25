package com.pathplanner.lib.pathfinding;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import java.util.List;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.Pair;

/** Interface for a pathfinder that can be used by PPLib's pathfinding commands */
public interface Pathfinder {

  /**
   * Check whether a request is ready to consume, including a no-route result.
   *
   * @return True if a new path is available
   */
  boolean isNewPathAvailable();

  /**
   * Consume the latest request. A null result after a positive availability check means no route.
   *
   * @param constraints The path constraints to use when creating the path
   * @param goalHeading The requested heading, used at every waypoint by {@link GridPathfinder}
   * @return The PathPlannerPath created from the points calculated by the pathfinder
   */
  PathPlannerPath getCurrentPath(PathConstraints constraints, Rotation2d goalHeading);

  /**
   * Consume an update for a running motion. Return the active path to continue following it, or
   * null if no route exists. Custom planners can keep implementing getCurrentPath alone.
   */
  default PathPlannerPath getPathUpdate(
      Translation2d position,
      PathPlannerPath active,
      PathPlannerPath.PathNode target,
      PathConstraints constraints,
      Rotation2d heading,
      PathPlannerPath.EndTolerance tolerance) {
    var route = getCurrentPath(constraints, heading);
    return route == null || tolerance == null ? route : route.withEndTolerance(tolerance);
  }

  /** Whether an early handoff from the current waypoint to the next is safe. */
  default boolean canAdvance(Translation2d position, Translation2d target, Translation2d next) {
    return true;
  }

  /**
   * Set the start position to pathfind from
   *
   * @param startPosition Start position on the field. If this is within an obstacle it will be
   *     moved to the nearest non-obstacle node.
   */
  void setStartPosition(Translation2d startPosition);

  /**
   * Set the goal position to pathfind to
   *
   * @param goalPosition Goal position on the field. If this is within an obstacle it will be moved
   *     to the nearest non-obstacle node.
   */
  void setGoalPosition(Translation2d goalPosition);

  /**
   * Set the dynamic obstacles that should be avoided while pathfinding.
   *
   * @param obs A List of Translation2d pairs representing obstacles. Each Translation2d represents
   *     opposite corners of a bounding box.
   * @param currentRobotPos The current position of the robot. This is needed to change the start
   *     position of the path to properly avoid obstacles
   */
  void setDynamicObstacles(
      List<Pair<Translation2d, Translation2d>> obs, Translation2d currentRobotPos);
}
