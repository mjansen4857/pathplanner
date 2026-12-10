package com.pathplanner.lib.pathfinding;

import com.pathplanner.lib.path.*;
import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.util.*;
import java.util.concurrent.locks.ReadWriteLock;
import java.util.concurrent.locks.ReentrantReadWriteLock;
import org.json.simple.JSONObject;
import org.json.simple.parser.JSONParser;
import org.json.simple.parser.ParseException;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.Filesystem;
import org.wpilib.util.Pair;

/** AD* search and line-of-sight simplification on a field-centered obstacle grid. */
public class LocalADStar implements Pathfinder {

  private static final double EPS = 2.5;

  private double nodeSize = 0.2;

  private int nodesX = (int) Math.ceil(16.54 / nodeSize);

  private int nodesY = (int) Math.ceil(8.02 / nodeSize);

  private final HashMap<GridPosition, Double> g = new HashMap<>();

  private final HashMap<GridPosition, Double> rhs = new HashMap<>();

  private final HashMap<GridPosition, Pair<Double, Double>> open = new HashMap<>();

  private final HashMap<GridPosition, Pair<Double, Double>> incons = new HashMap<>();

  private final Set<GridPosition> closed = new HashSet<>();

  private final Set<GridPosition> staticObstacles = new HashSet<>();

  private final Set<GridPosition> dynamicObstacles = new HashSet<>();

  private final Set<GridPosition> requestObstacles = new HashSet<>();

  private GridPosition requestStart;

  private Translation2d requestRealStartPos;

  private GridPosition requestGoal;

  private Translation2d requestRealGoalPos;

  private double eps;

  private final Thread planningThread;

  private boolean requestMinor = true;

  private boolean requestMajor = true;

  private boolean requestReset = true;

  private volatile boolean newPathAvailable;
  private long requestGeneration;

  private final ReadWriteLock pathLock = new ReentrantReadWriteLock();

  private final ReadWriteLock requestLock = new ReentrantReadWriteLock();

  private List<Translation2d> currentWaypoints = new ArrayList<>();

  /** Create a new pathfinder that runs AD* locally in a background thread */
  public LocalADStar() {
    this(new File(Filesystem.getDeployDirectory(), "pathplanner/navgrid.json"));
  }

  /** Create a planner using a specified navgrid, or the default empty field when absent. */
  public LocalADStar(File navGridFile) {
    planningThread = new Thread(this::runThread);
    requestRealStartPos = Translation2d.ZERO;
    requestRealGoalPos = Translation2d.ZERO;
    if (navGridFile.exists()) {
      try (var reader = new BufferedReader(new FileReader(navGridFile))) {
        var grid = GraphJson.object(new JSONParser().parse(reader), "navgrid");
        loadGrid(grid);
      } catch (IOException | ParseException | IllegalArgumentException ignored) {
        // A missing or malformed file uses the default empty grid in its entirety.
      }
    }
    requestObstacles.addAll(staticObstacles);
    requestStart = findClosestNonObstacle(getGridPos(Translation2d.ZERO), requestObstacles);
    requestGoal = requestStart;
    planningThread.setDaemon(true);
    planningThread.setName("ADStar Planning Thread");
    planningThread.start();
  }

  private void loadGrid(JSONObject file) {
    double size = GraphJson.number(file, "nodeSizeMeters");
    var field = GraphJson.position(file, "field_size");
    var rows = GraphJson.array(file, "grid");
    double expectedCols = Math.ceil(field.getX() / size);
    if (size <= 0
        || field.getX() <= 0
        || field.getY() <= 0
        || rows.isEmpty()
        || rows.size() != Math.ceil(field.getY() / size)) {
      throw new IllegalArgumentException("Invalid navgrid dimensions");
    }

    Set<GridPosition> obstacles = new HashSet<>();
    for (int row = 0; row < rows.size(); row++) {
      if (!(rows.get(row) instanceof List<?> cells)
          || cells.isEmpty()
          || cells.size() != expectedCols) {
        throw new IllegalArgumentException("Invalid navgrid row " + row);
      }
      for (int col = 0; col < cells.size(); col++) {
        if (!(cells.get(col) instanceof Boolean blocked))
          throw new IllegalArgumentException("Invalid navgrid cell");
        if (blocked) obstacles.add(new GridPosition(col, row));
      }
    }
    nodeSize = size;
    nodesY = rows.size();
    nodesX = (int) expectedCols;
    staticObstacles.addAll(obstacles);
  }

  /**
   * Get if a new path has been calculated since the last time a path was retrieved
   *
   * @return True if a new path is available
   */
  @Override
  public boolean isNewPathAvailable() {
    return newPathAvailable;
  }

  /**
   * Get the most recently calculated path
   *
   * @param constraints The path constraints to use when creating the path
   * @param goalHeading The heading of the final waypoint
   * @return The PathPlannerPath created from the points calculated by the pathfinder
   */
  @Override
  public PathPlannerPath getCurrentPath(PathConstraints constraints, Rotation2d goalHeading) {
    List<Translation2d> points;
    pathLock.writeLock().lock();
    try {
      if (!newPathAvailable) return null;
      points = currentWaypoints;
      newPathAvailable = false;
    } finally {
      pathLock.writeLock().unlock();
    }
    if (points.isEmpty()) return null;
    var limits =
        constraints.unlimited()
            ? Waypoint.Limits.DEFAULT
            : new Waypoint.Limits(
                constraints.maxVelocityMPS(),
                constraints.maxAngularVelocityRadPerSec(),
                constraints.maxAngularAccelerationRadPerSecSq());
    var waypoints = new ArrayList<Waypoint>();
    for (int i = 0; i < points.size() - 1; i++)
      waypoints.add(Waypoint.translation(points.get(i), limits));
    waypoints.add(Waypoint.pose(points.getLast(), goalHeading, limits));
    // Stay close to planned corners before handing off to the next line segment.
    return PathPlannerPath.fromWaypoints(waypoints, new PathPlannerPath.Distance(0.1));
  }

  /**
   * Set the start position to pathfind from
   *
   * @param startPosition Start position on the field. If this is within an obstacle it will be
   *     moved to the nearest non-obstacle node.
   */
  @Override
  public void setStartPosition(Translation2d startPosition) {
    requestLock.writeLock().lock();
    try {
      GridPosition startPos = findClosestNonObstacle(getGridPos(startPosition), requestObstacles);
      if (Objects.equals(startPos, requestStart) && startPosition.equals(requestRealStartPos))
        return;
      if (requestStart == null && startPos != null) requestReset = true;
      requestStart = startPos;
      requestRealStartPos = startPosition;
      requestMinor = true;
      requestGeneration++;
      newPathAvailable = false;
    } finally {
      requestLock.writeLock().unlock();
    }
  }

  /**
   * Set the goal position to pathfind to
   *
   * @param goalPosition Goal position on the field. f this is within an obstacle it will be moved
   *     to the nearest non-obstacle node.
   */
  @Override
  public void setGoalPosition(Translation2d goalPosition) {
    requestLock.writeLock().lock();
    try {
      requestGoal = findClosestNonObstacle(getGridPos(goalPosition), requestObstacles);
      requestRealGoalPos = goalPosition;
      requestMinor = true;
      requestMajor = true;
      requestReset = true;
      requestGeneration++;
      newPathAvailable = false;
    } finally {
      requestLock.writeLock().unlock();
    }
  }

  /**
   * Set the dynamic obstacles that should be avoided while pathfinding.
   *
   * @param obs A List of Translation2d pairs representing obstacles. Each Translation2d represents
   *     opposite corners of a bounding box.
   * @param currentRobotPos The current position of the robot. This is needed to change the start
   *     position of the path if the robot is now within an obstacle.
   */
  @Override
  public void setDynamicObstacles(
      List<Pair<Translation2d, Translation2d>> obs, Translation2d currentRobotPos) {
    Set<GridPosition> newObs = new HashSet<>();
    for (var obstacle : obs) {
      var gridPos1 = getGridPos(obstacle.getFirst());
      var gridPos2 = getGridPos(obstacle.getSecond());
      int minX = Math.max(0, Math.min(gridPos1.x, gridPos2.x));
      int maxX = Math.min(nodesX - 1, Math.max(gridPos1.x, gridPos2.x));
      int minY = Math.max(0, Math.min(gridPos1.y, gridPos2.y));
      int maxY = Math.min(nodesY - 1, Math.max(gridPos1.y, gridPos2.y));
      for (int x = minX; x <= maxX; x++) {
        for (int y = minY; y <= maxY; y++) {
          newObs.add(new GridPosition(x, y));
        }
      }
    }
    requestLock.writeLock().lock();
    try {
      if (newObs.equals(dynamicObstacles)) return;
      dynamicObstacles.clear();
      dynamicObstacles.addAll(newObs);
      requestObstacles.clear();
      requestObstacles.addAll(staticObstacles);
      requestObstacles.addAll(dynamicObstacles);
      requestStart = findClosestNonObstacle(getGridPos(currentRobotPos), requestObstacles);
      requestRealStartPos = currentRobotPos;
      setGoalPosition(requestRealGoalPos);
    } finally {
      requestLock.writeLock().unlock();
    }
  }

  private record Work(
      long generation,
      boolean reset,
      boolean minor,
      boolean major,
      GridPosition start,
      GridPosition goal,
      Translation2d realStart,
      Translation2d realGoal,
      Set<GridPosition> obstacles) {}

  private Work takeWork() {
    requestLock.writeLock().lock();
    try {
      if (!requestReset && !requestMinor && !requestMajor) return null;
      var work =
          new Work(
              requestGeneration,
              requestReset,
              requestMinor,
              requestMajor,
              requestStart,
              requestGoal,
              requestRealStartPos,
              requestRealGoalPos,
              Set.copyOf(requestObstacles));
      requestReset = false;
      if (requestStart == null || requestGoal == null || (!requestMinor && eps - 0.5 <= 1.0)) {
        requestMajor = false;
      }
      requestMinor = false;
      return work;
    } finally {
      requestLock.writeLock().unlock();
    }
  }

  @SuppressWarnings("BusyWait")
  private void runThread() {
    boolean needsReset = false;
    while (!Thread.currentThread().isInterrupted()) {
      Work work = takeWork();
      if (work == null) {
        try {
          Thread.sleep(10);
        } catch (InterruptedException e) {
          Thread.currentThread().interrupt();
        }
        continue;
      }
      try {
        if (work.start() == null || work.goal() == null) {
          publish(work.generation(), List.of());
          needsReset = true;
        } else {
          doWork(
              work.generation(),
              needsReset || work.reset(),
              work.minor(),
              work.major(),
              work.start(),
              work.goal(),
              work.realStart(),
              work.realGoal(),
              work.obstacles());
          needsReset = false;
        }
      } catch (RuntimeException failure) {
        // Fail this generation once. A subsequent request gets a clean search state.
        needsReset = true;
        requestLock.writeLock().lock();
        try {
          if (work.generation() == requestGeneration) {
            requestMajor = false;
            publish(work.generation(), List.of());
          }
        } finally {
          requestLock.writeLock().unlock();
        }
      }
    }
  }

  private void doWork(
      long generation,
      boolean needsReset,
      boolean doMinor,
      boolean doMajor,
      GridPosition sStart,
      GridPosition sGoal,
      Translation2d realStartPos,
      Translation2d realGoalPos,
      Set<GridPosition> obstacles) {
    if (needsReset) {
      reset(sStart, sGoal);
    }
    if (doMinor) {
      computeOrImprovePath(sStart, sGoal, obstacles);
      List<GridPosition> pathPositions = extractPath(sStart, sGoal, obstacles);
      publish(generation, createWaypoints(pathPositions, realStartPos, realGoalPos, obstacles));
    } else if (doMajor) {
      if (eps > 1.0) {
        eps -= 0.5;
        open.putAll(incons);
        open.replaceAll((s, v) -> key(s, sStart));
        closed.clear();
        computeOrImprovePath(sStart, sGoal, obstacles);
        List<GridPosition> pathPositions = extractPath(sStart, sGoal, obstacles);
        publish(generation, createWaypoints(pathPositions, realStartPos, realGoalPos, obstacles));
      }
    }
  }

  private void publish(long generation, List<Translation2d> points) {
    requestLock.readLock().lock();
    pathLock.writeLock().lock();
    try {
      if (generation == requestGeneration) {
        currentWaypoints = List.copyOf(points);
        newPathAvailable = true;
      }
    } finally {
      pathLock.writeLock().unlock();
      requestLock.readLock().unlock();
    }
  }

  private List<GridPosition> extractPath(
      GridPosition start, GridPosition goal, Set<GridPosition> obstacles) {
    List<GridPosition> path = new ArrayList<>();
    Set<GridPosition> visited = new HashSet<>();
    GridPosition current = start;
    while (visited.add(current)) {
      path.add(current);
      if (current.equals(goal)) return path;
      GridPosition best = null;
      double bestCost = Double.POSITIVE_INFINITY;
      for (GridPosition neighbor : getOpenNeighbors(current, obstacles)) {
        if (visited.contains(neighbor)) continue;
        double costToGoal = cost(current, neighbor, obstacles) + g.get(neighbor);
        if (costToGoal < bestCost) {
          best = neighbor;
          bestCost = costToGoal;
        }
      }
      if (best == null) break;
      current = best;
    }
    return List.of();
  }

  private List<Translation2d> createWaypoints(
      List<GridPosition> path,
      Translation2d realStartPos,
      Translation2d realGoalPos,
      Set<GridPosition> obstacles) {
    if (path.isEmpty()) return List.of();
    // A goal that was shifted out of an obstacle must retain the free cell's center.
    if (!path.getLast().equals(getGridPos(realGoalPos)))
      realGoalPos = gridPosToTranslation2d(path.getLast());
    if (path.size() == 1) return List.of(realStartPos, realGoalPos);
    List<GridPosition> simplifiedPath = new ArrayList<>();
    simplifiedPath.add(path.get(0));
    for (int i = 1; i < path.size() - 1; i++) {
      if (!walkable(simplifiedPath.get(simplifiedPath.size() - 1), path.get(i + 1), obstacles)) {
        simplifiedPath.add(path.get(i));
      }
    }
    simplifiedPath.add(path.get(path.size() - 1));
    List<Translation2d> fieldPosPath = new ArrayList<>();
    for (GridPosition pos : simplifiedPath) {
      fieldPosPath.add(gridPosToTranslation2d(pos));
    }
    if (fieldPosPath.size() < 2) {
      return new ArrayList<>();
    }
    // Replace start and end positions with their real positions
    fieldPosPath.set(0, realStartPos);
    fieldPosPath.set(fieldPosPath.size() - 1, realGoalPos);
    return fieldPosPath;
  }

  private GridPosition findClosestNonObstacle(GridPosition pos, Set<GridPosition> obstacles) {
    if (pos.x < 0 || pos.x >= nodesX || pos.y < 0 || pos.y >= nodesY) return null;
    if (!obstacles.contains(pos)) {
      return pos;
    }
    Set<GridPosition> visited = new HashSet<>();
    Queue<GridPosition> queue = new LinkedList<>(getAllNeighbors(pos));
    while (!queue.isEmpty()) {
      GridPosition check = queue.poll();
      if (!obstacles.contains(check)) {
        return check;
      }
      visited.add(check);
      for (GridPosition neighbor : getAllNeighbors(check)) {
        if (!visited.contains(neighbor) && !queue.contains(neighbor)) {
          queue.add(neighbor);
        }
      }
    }
    return null;
  }

  private boolean walkable(GridPosition s1, GridPosition s2, Set<GridPosition> obstacles) {
    int x0 = s1.x;
    int y0 = s1.y;
    int x1 = s2.x;
    int y1 = s2.y;
    int dx = Math.abs(x1 - x0);
    int dy = Math.abs(y1 - y0);
    int x = x0;
    int y = y0;
    int n = 1 + dx + dy;
    int xInc = (x1 > x0) ? 1 : -1;
    int yInc = (y1 > y0) ? 1 : -1;
    int error = dx - dy;
    dx *= 2;
    dy *= 2;
    for (; n > 0; n--) {
      if (obstacles.contains(new GridPosition(x, y))) {
        return false;
      }
      if (x == x1 && y == y1) return true;
      if (error > 0) {
        x += xInc;
        error -= dy;
      } else if (error < 0) {
        y += yInc;
        error += dx;
      } else {
        if (isCollision(new GridPosition(x, y), new GridPosition(x + xInc, y + yInc), obstacles))
          return false;
        x += xInc;
        y += yInc;
        error -= dy;
        error += dx;
        n--;
      }
    }
    return true;
  }

  private void reset(GridPosition sStart, GridPosition sGoal) {
    g.clear();
    rhs.clear();
    open.clear();
    incons.clear();
    closed.clear();
    for (int x = 0; x < nodesX; x++) {
      for (int y = 0; y < nodesY; y++) {
        g.put(new GridPosition(x, y), Double.POSITIVE_INFINITY);
        rhs.put(new GridPosition(x, y), Double.POSITIVE_INFINITY);
      }
    }
    rhs.put(sGoal, 0.0);
    eps = EPS;
    open.put(sGoal, key(sGoal, sStart));
  }

  private void computeOrImprovePath(
      GridPosition sStart, GridPosition sGoal, Set<GridPosition> obstacles) {
    while (true) {
      var sv = topKey();
      if (sv == null) {
        break;
      }
      var s = sv.getFirst();
      var v = sv.getSecond();
      if (comparePair(v, key(sStart, sStart)) >= 0 && rhs.get(sStart).equals(g.get(sStart))) {
        break;
      }
      open.remove(s);
      if (g.get(s) > rhs.get(s)) {
        g.put(s, rhs.get(s));
        closed.add(s);
        for (GridPosition sn : getOpenNeighbors(s, obstacles)) {
          updateState(sn, sStart, sGoal, obstacles);
        }
      } else {
        g.put(s, Double.POSITIVE_INFINITY);
        for (GridPosition sn : getOpenNeighbors(s, obstacles)) {
          updateState(sn, sStart, sGoal, obstacles);
        }
        updateState(s, sStart, sGoal, obstacles);
      }
    }
  }

  private void updateState(
      GridPosition s, GridPosition sStart, GridPosition sGoal, Set<GridPosition> obstacles) {
    if (!s.equals(sGoal)) {
      rhs.put(s, Double.POSITIVE_INFINITY);
      for (GridPosition x : getOpenNeighbors(s, obstacles)) {
        rhs.put(s, Math.min(rhs.get(s), g.get(x) + cost(s, x, obstacles)));
      }
    }
    open.remove(s);
    if (!g.get(s).equals(rhs.get(s))) {
      if (!closed.contains(s)) {
        open.put(s, key(s, sStart));
      } else {
        incons.put(s, Pair.of(0.0, 0.0));
      }
    }
  }

  private double cost(GridPosition sStart, GridPosition sGoal, Set<GridPosition> obstacles) {
    if (isCollision(sStart, sGoal, obstacles)) {
      return Double.POSITIVE_INFINITY;
    }
    return heuristic(sStart, sGoal);
  }

  private boolean isCollision(GridPosition sStart, GridPosition sEnd, Set<GridPosition> obstacles) {
    if (obstacles.contains(sStart) || obstacles.contains(sEnd)) {
      return true;
    }
    if (sStart.x != sEnd.x && sStart.y != sEnd.y) {
      GridPosition s1;
      GridPosition s2;
      if (sEnd.x - sStart.x == sStart.y - sEnd.y) {
        s1 = new GridPosition(Math.min(sStart.x, sEnd.x), Math.min(sStart.y, sEnd.y));
        s2 = new GridPosition(Math.max(sStart.x, sEnd.x), Math.max(sStart.y, sEnd.y));
      } else {
        s1 = new GridPosition(Math.min(sStart.x, sEnd.x), Math.max(sStart.y, sEnd.y));
        s2 = new GridPosition(Math.max(sStart.x, sEnd.x), Math.min(sStart.y, sEnd.y));
      }
      return obstacles.contains(s1) || obstacles.contains(s2);
    }
    return false;
  }

  private List<GridPosition> getOpenNeighbors(GridPosition s, Set<GridPosition> obstacles) {
    List<GridPosition> ret = new ArrayList<>();
    for (int xMove = -1; xMove <= 1; xMove++) {
      for (int yMove = -1; yMove <= 1; yMove++) {
        GridPosition sNext = new GridPosition(s.x + xMove, s.y + yMove);
        if (!obstacles.contains(sNext)
            && sNext.x >= 0
            && sNext.x < nodesX
            && sNext.y >= 0
            && sNext.y < nodesY) {
          ret.add(sNext);
        }
      }
    }
    return ret;
  }

  private List<GridPosition> getAllNeighbors(GridPosition s) {
    List<GridPosition> ret = new ArrayList<>();
    for (int xMove = -1; xMove <= 1; xMove++) {
      for (int yMove = -1; yMove <= 1; yMove++) {
        GridPosition sNext = new GridPosition(s.x + xMove, s.y + yMove);
        if (sNext.x >= 0 && sNext.x < nodesX && sNext.y >= 0 && sNext.y < nodesY) {
          ret.add(sNext);
        }
      }
    }
    return ret;
  }

  private Pair<Double, Double> key(GridPosition s, GridPosition sStart) {
    if (g.get(s) > rhs.get(s)) {
      return Pair.of(rhs.get(s) + eps * heuristic(sStart, s), rhs.get(s));
    } else {
      return Pair.of(g.get(s) + heuristic(sStart, s), g.get(s));
    }
  }

  private Pair<GridPosition, Pair<Double, Double>> topKey() {
    Map.Entry<GridPosition, Pair<Double, Double>> min = null;
    for (var entry : open.entrySet()) {
      if (min == null || comparePair(entry.getValue(), min.getValue()) < 0) {
        min = entry;
      }
    }
    if (min == null) {
      return null;
    }
    return Pair.of(min.getKey(), min.getValue());
  }

  private double heuristic(GridPosition sStart, GridPosition sGoal) {
    return Math.hypot(sGoal.x - sStart.x, sGoal.y - sStart.y);
  }

  private int comparePair(Pair<Double, Double> a, Pair<Double, Double> b) {
    int first = Double.compare(a.getFirst(), b.getFirst());
    if (first == 0) {
      return Double.compare(a.getSecond(), b.getSecond());
    } else {
      return first;
    }
  }

  private GridPosition getGridPos(Translation2d pos) {
    int x = (int) Math.floor(pos.getX() / nodeSize + nodesX / 2.0);
    int y = (int) Math.floor(pos.getY() / nodeSize + nodesY / 2.0);
    return new GridPosition(x, y);
  }

  private Translation2d gridPosToTranslation2d(GridPosition pos) {
    return new Translation2d(
        (pos.x + 0.5 - nodesX / 2.0) * nodeSize, (pos.y + 0.5 - nodesY / 2.0) * nodeSize);
  }

  /**
   * Represents a node in the pathfinding grid
   *
   * @param x X index in the grid
   * @param y Y index in the grid
   */
  public record GridPosition(int x, int y) implements Comparable<GridPosition> {

    @Override
    public int compareTo(GridPosition o) {
      if (x == o.x) {
        return Integer.compare(y, o.y);
      } else {
        return Integer.compare(x, o.x);
      }
    }
  }
}
