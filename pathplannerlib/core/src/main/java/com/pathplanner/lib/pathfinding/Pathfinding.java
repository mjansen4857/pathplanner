package com.pathplanner.lib.pathfinding;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.Pair;

/**
 * Static class for interacting with the chosen pathfinding implementation from the pathfinding
 * commands
 */
public class Pathfinding {

  private static Pathfinder pathfinder;

  /** Get the current planner, initializing the default on first use. */
  public static Pathfinder getPathfinder() {
    ensureInitialized();
    return pathfinder;
  }

  /**
   * Set the pathfinder that should be used by the path following commands
   *
   * @param pathfinder The pathfinder to use
   */
  public static void setPathfinder(Pathfinder pathfinder) {
    Pathfinding.pathfinder = pathfinder;
  }

  /** Ensure that a pathfinding implementation has been chosen. If not, set it to the default. */
  public static void ensureInitialized() {
    if (pathfinder == null) {
      pathfinder = new GridPathfinder();
    }
  }

  /**
   * Check whether a request is ready to consume, including a no-route result.
   *
   * @return True if a new path is available
   */
  public static boolean isNewPathAvailable() {
    return getPathfinder().isNewPathAvailable();
  }

  /**
   * Get the most recently calculated path
   *
   * @param constraints The path constraints to use when creating the path
   * @param goalHeading The requested heading, used at every waypoint by {@link GridPathfinder}
   * @return The PathPlannerPath created from the points calculated by the pathfinder
   */
  public static PathPlannerPath getCurrentPath(
      PathConstraints constraints, Rotation2d goalHeading) {
    return getPathfinder().getCurrentPath(Objects.requireNonNull(constraints), goalHeading);
  }

  /**
   * Set the start position to pathfind from
   *
   * @param startPosition Start position on the field. If this is within an obstacle it will be
   *     moved to the nearest non-obstacle node.
   */
  public static void setStartPosition(Translation2d startPosition) {
    getPathfinder().setStartPosition(startPosition);
  }

  /**
   * Set the goal position to pathfind to
   *
   * @param goalPosition Goal position on the field. If this is within an obstacle it will be moved
   *     to the nearest non-obstacle node.
   */
  public static void setGoalPosition(Translation2d goalPosition) {
    getPathfinder().setGoalPosition(goalPosition);
  }

  /**
   * Set the dynamic obstacles that should be avoided while pathfinding.
   *
   * @param obs A List of Translation2d pairs representing obstacles. Each Translation2d represents
   *     opposite corners of a bounding box.
   * @param currentRobotPos The current position of the robot. This is needed to change the start
   *     position of the path if the robot is now within an obstacle.
   */
  public static void setDynamicObstacles(
      List<Pair<Translation2d, Translation2d>> obs, Translation2d currentRobotPos) {
    getPathfinder().setDynamicObstacles(obs, currentRobotPos);
  }
}
