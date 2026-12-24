package com.pathplanner.lib.pathfinding;

import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonElement;
import com.pathplanner.lib.path.GraphJson;
import com.pathplanner.lib.path.PathConstraints;
import java.io.File;
import java.io.IOException;
import java.net.URISyntaxException;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.Pair;

class NavGridTest {
  private static File fixture(String name) throws URISyntaxException {
    return new File(NavGridTest.class.getResource("/pathplanner/pathfinding/" + name).toURI());
  }

  private static Translation2d point(JsonElement value) {
    var xy = value.getAsJsonArray();
    return new Translation2d(xy.get(0).getAsDouble(), xy.get(1).getAsDouble());
  }

  @Test
  void followsTheSharedRoutes() throws IOException, URISyntaxException {
    var grid = new NavGrid(fixture("navgrid.json"));
    var cases =
        GraphJson.read(fixture("routes.json").toPath(), data -> GraphJson.array(data, "cases"));
    for (var entry : cases) {
      var test = entry.getAsJsonObject();
      var expected = test.getAsJsonArray("path").asList().stream().map(NavGridTest::point).toList();
      var actual = grid.findPath(point(test.get("start")), point(test.get("goal")));
      assertEquals(expected, actual, test.get("name").getAsString());
    }
  }

  @Test
  void checksExactSegmentsAndReplacesOnlyTheDynamicLayer() throws URISyntaxException {
    var grid = new NavGrid(fixture("navgrid.json"));
    var a = new Translation2d(-3, 0.5);
    var b = new Translation2d(0, 0.5);
    assertFalse(grid.clear(a, b), "Travel along a blocked cell edge");
    assertFalse(grid.clear(b, a));
    assertTrue(grid.clear(new Translation2d(-3, 0.51), new Translation2d(0, 0.51)));
    var fixed = new Translation2d(-1, 0);
    assertFalse(grid.setDynamicObstacles(List.of(Pair.of(fixed, fixed))));
    assertFalse(
        grid.setDynamicObstacles(
            List.of(Pair.of(new Translation2d(5, 4), new Translation2d(8, 6)))));
    assertTrue(
        grid.setDynamicObstacles(
            List.of(Pair.of(new Translation2d(10, 10), new Translation2d(-10, -10)))));
    assertTrue(grid.findPath(a, b).isEmpty());
    assertTrue(grid.setDynamicObstacles(List.of()));
    assertTrue(grid.blocked(fixed));
    assertFalse(grid.blocked(a));
    assertFalse(grid.setDynamicObstacles(List.of()));
  }

  @Test
  void detectsBlockedEdgesDespiteDecimalCellRounding() throws URISyntaxException {
    var grid = new NavGrid(fixture("fine-grid.json"));
    var bottom = new Translation2d(0, -0.2);
    var left = new Translation2d(-0.4, 0);
    grid.setDynamicObstacles(List.of(Pair.of(bottom, bottom), Pair.of(left, left)));

    // Both boundaries round slightly above 1 in grid coordinates.
    var a = new Translation2d(-0.3, -0.15);
    var b = new Translation2d(0.3, -0.15);
    assertFalse(grid.clear(a, b));
    assertFalse(grid.clear(b, a));
    assertTrue(grid.clear(new Translation2d(-0.3, -0.149999), new Translation2d(0.3, -0.149999)));

    var c = new Translation2d(-0.35, -0.2);
    var d = new Translation2d(-0.35, 0.2);
    assertFalse(grid.clear(c, d));
    assertFalse(grid.clear(d, c));
    assertTrue(grid.clear(new Translation2d(-0.349999, -0.2), new Translation2d(-0.349999, 0.2)));
  }

  @Test
  void fallsBackWithoutKeepingPartialGridData() throws URISyntaxException {
    var grid = new NavGrid(fixture("malformed.json"));
    assertEquals(0.2, grid.cellSize());
    assertEquals(83, grid.width());
    assertEquals(41, grid.height());
    assertTrue(grid.clear(new Translation2d(-2, 0), new Translation2d(2, 0)));
    var center = new Translation2d(-5.8, 0);
    grid.setDynamicObstacles(List.of(Pair.of(center, center)));
    assertEquals(new Translation2d(-5.8, -0.2), grid.nearest(center));
  }

  @Test
  void retriesOriginalGoalAfterAnObstacleClears() throws URISyntaxException {
    var planner = new GridPathfinder(fixture("navgrid.json"));
    var start = new Translation2d(-3, 1);
    var goal = new Translation2d(-0.1, 1);
    var limits = new PathConstraints(1, 3, 4);
    var heading = Rotation2d.fromDegrees(45);
    planner.setStartPosition(start);
    planner.setGoalPosition(goal);
    planner.setDynamicObstacles(List.of(Pair.of(goal, goal)), start);
    var shifted = planner.getCurrentPath(limits, heading).nodes().getLast().waypoint();
    assertEquals(new Translation2d(-1, 1), shifted.position());
    assertEquals(heading, shifted.headingAt(shifted.position(), Rotation2d.ZERO));
    planner.setDynamicObstacles(List.of(Pair.of(goal, goal)), start);
    assertFalse(planner.isNewPathAvailable());
    var moved = new Translation2d(-2, 1);
    planner.setDynamicObstacles(List.of(), moved);
    var restored = planner.getCurrentPath(limits, heading);
    assertEquals(moved, restored.root().waypoint().position());
    assertEquals(goal, restored.nodes().getLast().waypoint().position());
  }

  @Test
  void matchesDijkstraReachabilityAndNeverExceedsTheGridDistance() throws URISyntaxException {
    var grid = new NavGrid(fixture("navgrid.json"));
    int count = grid.width() * grid.height();
    var centers = new Translation2d[count];
    for (int i = 0; i < count; i++) {
      centers[i] = new Translation2d(i % grid.width() - 3, i / grid.width() - 2);
      assertEquals(i, grid.cell(centers[i]));
    }
    for (int start = 0; start < count; start++) {
      if (grid.blocked(centers[start])) continue;
      var distances = dijkstra(grid, centers, start);
      for (int goal = 0; goal < count; goal++) {
        if (grid.blocked(centers[goal])) continue;
        var path = grid.findPath(centers[start], centers[goal]);
        assertEquals(Double.isFinite(distances[goal]), !path.isEmpty());
        if (path.isEmpty()) continue;
        assertEquals(centers[start], path.getFirst());
        assertEquals(centers[goal], path.getLast());
        double length = 0;
        for (int i = 1; i < path.size(); i++) {
          assertTrue(grid.clear(path.get(i - 1), path.get(i)));
          length += path.get(i - 1).getDistance(path.get(i));
        }
        assertTrue(length <= distances[goal] + 1e-9);
      }
    }
  }

  // Independent exhaustive search on the one-meter fixture. A shortcut may reduce this cost.
  private static double[] dijkstra(NavGrid grid, Translation2d[] centers, int start) {
    double[] distance = new double[centers.length];
    Arrays.fill(distance, Double.POSITIVE_INFINITY);
    distance[start] = 0;
    boolean[] closed = new boolean[centers.length];
    while (true) {
      int u = -1;
      for (int i = 0; i < centers.length; i++) {
        if (!closed[i] && (u < 0 || distance[i] < distance[u])) u = i;
      }
      if (u < 0 || !Double.isFinite(distance[u])) return distance;
      closed[u] = true;
      var a = centers[u];
      for (int v = 0; v < centers.length; v++) {
        var b = centers[v];
        if (closed[v] || grid.blocked(b) || a.getDistance(b) > Math.sqrt(2)) continue;
        if (grid.blocked(new Translation2d(a.getX(), b.getY()))
            || grid.blocked(new Translation2d(b.getX(), a.getY()))) continue;
        distance[v] = Math.min(distance[v], distance[u] + a.getDistance(b));
      }
    }
  }
}
