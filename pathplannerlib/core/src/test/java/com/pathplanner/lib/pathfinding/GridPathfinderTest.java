package com.pathplanner.lib.pathfinding;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.EndTolerance;
import com.pathplanner.lib.path.Waypoint;
import java.io.File;
import java.util.List;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.Pair;

class GridPathfinderTest {
  private final GridPathfinder planner = new GridPathfinder(new File("missing-navgrid.json"));
  private final Translation2d start = new Translation2d(-2, 0);
  private final Translation2d goal = new Translation2d(2, 0);
  private final PathConstraints limits = new PathConstraints(2, 3, 4);
  private final EndTolerance tolerance = new EndTolerance(.01, Math.toRadians(1));
  private final Rotation2d heading = Rotation2d.fromDegrees(45);
  private PathPlannerPath direct;

  private PathPlannerPath update(Translation2d position, PathPlannerPath active) {
    return planner.getPathUpdate(
        position,
        active,
        active == null ? null : active.nodes().get(1),
        limits,
        heading,
        tolerance);
  }

  @BeforeEach
  void planDirectRoute() {
    planner.setStartPosition(start);
    planner.setGoalPosition(goal);
    direct = update(start, null);
    assertEquals(2, direct.nodes().size());
  }

  @Test
  void usesRequestedHeadingAtEveryWaypointEvenOnADetour() {
    planner.setDynamicObstacles(List.of(Pair.of(Translation2d.ZERO, Translation2d.ZERO)), start);
    var detour = update(start, direct);
    assertTrue(detour.nodes().size() >= 3);
    for (var path : List.of(direct, detour)) {
      for (var node : path.nodes()) {
        assertEquals(Waypoint.Type.POSE, node.waypoint().type());
        assertEquals(heading, node.waypoint().rotation());
        assertEquals(limits, node.waypoint().constraints());
      }
    }
  }

  @Test
  void changingOnlyTheLimitsReplacesTheActiveRoute() {
    var nextLimits = new PathConstraints(.75, 1, 2);
    planner.setGoalPosition(goal);
    var replacement =
        planner.getPathUpdate(
            start, direct, direct.nodes().getLast(), nextLimits, heading, tolerance);
    assertNotSame(direct, replacement);
    for (var node : replacement.nodes()) {
      assertEquals(nextLimits, node.waypoint().constraints());
    }
  }

  @Test
  void changingOnlyTheHeadingReplacesTheActiveRoute() {
    var nextHeading = Rotation2d.fromDegrees(-90);
    planner.setGoalPosition(goal);
    var replacement =
        planner.getPathUpdate(
            start, direct, direct.nodes().getLast(), limits, nextHeading, tolerance);
    assertNotSame(direct, replacement);
    for (var node : replacement.nodes()) {
      assertEquals(nextHeading, node.waypoint().rotation());
    }
  }

  @Test
  void reroutesAroundBlockageButKeepsDetourForNegligibleSaving() {
    planner.setDynamicObstacles(List.of(Pair.of(Translation2d.ZERO, Translation2d.ZERO)), start);
    var detour = update(start, direct);
    assertNotSame(direct, detour);
    assertTrue(detour.nodes().size() >= 3);
    assertEquals(
        new PathPlannerPath.DistanceTransition(0.25), detour.branches().getLast().transition());
    double extra = detour.distanceToEnd(detour.root().id()) - start.getDistance(goal);
    assertTrue(extra > 0 && extra < .2);
    planner.setDynamicObstacles(List.of(), start);
    assertSame(detour, update(start, detour));
  }

  @Test
  void takesMeaningfulShortcutFromMeasuredPoseAndKeepsEndSettings() {
    var moved = new Translation2d(-1, 0);
    planner.setDynamicObstacles(
        List.of(Pair.of(new Translation2d(0, -1), new Translation2d(0, 1))), start);
    var detour = update(moved, direct);
    assertEquals(moved, detour.root().waypoint().position());
    assertTrue(detour.distanceToEnd(detour.root().id()) > moved.getDistance(goal) + .2);
    planner.setDynamicObstacles(List.of(), moved);
    var shortcut = update(moved, detour);
    assertNotSame(detour, shortcut);
    assertEquals(2, shortcut.nodes().size());
    assertEquals(heading, shortcut.nodes().getLast().waypoint().rotation());
    assertEquals(tolerance, shortcut.nodes().getLast().endTolerance());
  }

  @Test
  void avoidsSteeringBackOntoANewlyBlockedCenterline() {
    var moved = new Translation2d(0, .2);
    var obstacle = new Translation2d(.8, 0);
    planner.setDynamicObstacles(List.of(Pair.of(obstacle, obstacle)), moved);
    var replacement = update(moved, direct);
    assertNotSame(direct, replacement);
    assertEquals(moved, replacement.root().waypoint().position());
    assertEquals(2, replacement.nodes().size());
  }

  @Test
  void checksTheAreaSweptByCrossTrackCorrectionAfterDrift() {
    var moved = new Translation2d(.05, 1);
    // Within the bounding box, but above the line from the measured pose to the goal.
    var outside = new Translation2d(1.6, .4);
    planner.setDynamicObstacles(List.of(Pair.of(outside, outside)), moved);
    assertSame(direct, update(moved, direct));

    // Both routes are clear. One cell is inside the triangle and one straddles its x = 0.05 edge.
    for (var obstacle : List.of(new Translation2d(.6, .4), new Translation2d(0, .4))) {
      planner.setDynamicObstacles(List.of(Pair.of(obstacle, obstacle)), moved);
      var replacement = update(moved, direct);
      assertNotSame(direct, replacement);
      assertEquals(moved, replacement.root().waypoint().position());
      assertEquals(2, replacement.nodes().size());
    }
  }

  @Test
  void switchesAtOneCellOfSavings() {
    for (double offset : new double[] {.09999, .1}) {
      // Backtracking by 10 cm adds exactly one 20 cm cell to the remaining route.
      var active =
          PathPlannerPath.fromWaypoints(
              List.of(
                  Waypoint.translation(start, limits),
                  Waypoint.translation(new Translation2d(-2 - offset, 0), limits),
                  Waypoint.pose(goal, heading, limits)),
              tolerance);
      planner.setStartPosition(start);
      var result = update(start, active);
      assertNotNull(result);
      assertEquals(offset < .1, active == result);
    }
  }

  @Test
  void changeBehindRobotPreservesActivePath() {
    var moved = new Translation2d(1, 0);
    planner.setDynamicObstacles(
        List.of(Pair.of(new Translation2d(0, -1), new Translation2d(0, 1))), moved);
    assertSame(direct, update(moved, direct));
  }

  @Test
  void blockageAfterActiveSegmentForcesReplan() {
    var active =
        PathPlannerPath.fromWaypoints(
            List.of(
                Waypoint.translation(start, limits),
                Waypoint.translation(new Translation2d(-1, 0), limits),
                Waypoint.translation(new Translation2d(1, 0), limits),
                Waypoint.pose(goal, heading, limits)),
            tolerance);
    planner.setDynamicObstacles(List.of(Pair.of(Translation2d.ZERO, Translation2d.ZERO)), start);
    var replacement = update(start, active);
    assertNotSame(active, replacement);
    assertTrue(replacement.distanceToEnd(replacement.root().id()) > start.getDistance(goal));
  }

  @Test
  void restoresUnblockedGoalEvenWhenFartherAway() {
    var requested = new Translation2d(1.92, 0);
    planner.setGoalPosition(requested);
    planner.setDynamicObstacles(List.of(Pair.of(requested, requested)), start);
    var shifted = update(start, null);
    assertEquals(new Translation2d(1.8, 0), shifted.nodes().getLast().waypoint().position());
    planner.setDynamicObstacles(List.of(), start);
    assertEquals(requested, update(start, shifted).nodes().getLast().waypoint().position());
  }

  @Test
  void noRouteConsumesTheUpdate() {
    planner.setDynamicObstacles(
        List.of(Pair.of(new Translation2d(0, -5), new Translation2d(0, 5))), start);
    assertTrue(planner.isNewPathAvailable());
    assertNull(update(start, direct));
    assertFalse(planner.isNewPathAvailable());
  }
}
