package com.pathplanner.lib.path;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.config.PathFollowerGains;
import com.pathplanner.lib.controllers.PathEvents;
import com.pathplanner.lib.controllers.PathFollower;
import com.pathplanner.lib.graph.AutoGraph;
import com.pathplanner.lib.graph.AutoRunner;
import com.pathplanner.lib.path.PathPlannerPath.*;
import com.pathplanner.lib.pathfinding.LocalADStar;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.*;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class GraphTest {
  private static Path fixture(String name) throws Exception {
    return Path.of(GraphTest.class.getResource("/pathplanner/" + name).toURI());
  }

  private static Pose2d pose(double x, double y, double degrees) {
    return new Pose2d(x, y, Rotation2d.fromDegrees(degrees));
  }

  @Test
  void fluentChainsPreserveForkOrderHandoffsAndSharedDestinations() {
    var start = PathNode.translation(0, 0);
    var fork = PathNode.translation(1, 0).withEventOnTarget("enter");
    var turn = PathNode.pointTowards(2, 1, Translation2d.ZERO).withMaxVelocity(1.5);
    var end =
        PathNode.pose(0, 0, Rotation2d.ZERO).withEndTolerance(0.04, Rotation2d.fromDegrees(3));
    var left =
        PathBranch.from(fork)
            .to(turn)
            .withCondition("left")
            .withEventAt(0.5, "half")
            .withWaypoint(end);
    var builder =
        PathPlannerPath.startAt(start)
            .withWaypoint(fork, 0.6)
            .withBranch(left)
            .withBranch(PathBranch.from(fork).to(end));
    left.withEventAt(0.8, "afterSnapshot");
    var path = builder.build();
    assertEquals(4, path.nodes().size());
    assertEquals(List.of("enter"), path.node(fork.id()).waypoint().events());
    assertEquals(1.5, path.node(turn.id()).waypoint().limits().maxVelocity());
    assertEquals(0.04, path.node(end.id()).endTolerance().distanceMeters());
    assertEquals(new Distance(0.25), path.outgoing(start.id()).getFirst().transition());
    var exits = path.outgoing(fork.id());
    assertEquals(new Condition("left"), exits.getFirst().transition());
    assertEquals(List.of(new BranchEvent("half", 0.5)), exits.getFirst().events());
    assertEquals(new Distance(0.6), exits.getLast().transition());
    assertEquals(end.id(), exits.getLast().targetId());
    assertEquals(end.id(), path.outgoing(turn.id()).getFirst().targetId());
    assertTrue(path.outgoing(turn.id()).getFirst().events().isEmpty());
    assertThrows(
        IllegalArgumentException.class,
        () -> builder.withBranch(PathBranch.from(end).to(start)).build());
  }

  @Test
  void rejectsInvalidSyntaxAndQuotedNumbers(@TempDir Path dir) throws IOException {
    var file = dir.resolve("invalid.path");
    Files.writeString(file, "{distance: 2}");
    assertThrows(
        IOException.class, () -> GraphJson.read(file, json -> GraphJson.number(json, "distance")));
    Files.writeString(file, "{\"distance\": \"2\"}");
    assertThrows(
        IOException.class, () -> GraphJson.read(file, json -> GraphJson.number(json, "distance")));
  }

  @Test
  void brakingLimitsTheCombinedTranslationDemandAndAllowsSmallCorrections() {
    var path = PathPlannerPath.startAt(PathNode.translation(3, 0)).build();
    var speeds = new ChassisVelocities(3, 4, 0);
    var follower =
        new PathFollower(
            path,
            Pose2d.ZERO,
            speeds,
            name -> false,
            new PathEvents(name -> {}),
            PathFollowerGains.DEFAULT,
            0.05,
            2.0);

    // At 5 m/s one tick uses 0.25 m of the remaining 1.25 m. The cap is 2 m/s.
    var demand = follower.calculate(pose(2, 0.75, 0), speeds);
    assertEquals(2, Math.hypot(demand.vx, demand.vy), 1e-9);
    assertEquals(-2 * demand.vx, demand.vy, 1e-9);
    assertEquals(1, follower.calculate(pose(2.7, 0, 0), speeds).vx, 1e-9);
    assertEquals(0.8, follower.calculate(pose(2.8, 0, 0), speeds).vx, 1e-9);
  }

  @Test
  void speedUsesShortestReachablePolylineAfterEachHandoff() throws Exception {
    var path = PathPlannerPath.fromFile(fixture("paths/DistanceToEnd.path"));
    var start = pose(-0.05, 0, 0);
    var speeds = new ChassisVelocities();
    var follower = new PathFollower(path, start, speeds, name -> false, name -> {});

    // 5 cm to the fork, then two 10 cm legs along the shortest branch.
    assertEquals(4 * (0.05 + 0.1 + 0.1), follower.calculate(start, speeds).vx, 1e-9);
    follower.calculate(pose(0, 0, 0), speeds);
    // The other ending is now unreachable. Follow the long branch around its corner.
    assertEquals(4 * (0.15 + 0.4), follower.calculate(pose(0.15, 0, 0), speeds).vx, 1e-9);
    follower.calculate(pose(0.3, 0, 0), speeds);
    assertEquals(4 * 0.05, follower.calculate(pose(0.3, 0.35, 0), speeds).vy, 1e-9);
  }

  @Test
  void readsGuiUnitsAndFiresOnlySelectedBranchEvents() throws Exception {
    var path = PathPlannerPath.fromFile(fixture("paths/Branching.path"));
    assertEquals(Set.of("pickupReady"), path.conditionNames());
    assertEquals(Math.PI, path.node("pickup").waypoint().limits().maxAngularVelocity(), 1e-9);
    assertEquals(15, path.node("pickup").waypoint().rotation().getDegrees(), 1e-9);
    assertEquals(90, path.node("finish").waypoint().rotation().getDegrees(), 1e-9);
    var events = new ArrayList<String>();
    var speeds = new ChassisVelocities();
    var follower = new PathFollower(path, pose(-4, 0, 12), speeds, name -> false, events::add);
    follower.calculate(pose(-4, 0, 12), speeds);
    assertEquals("start", follower.targetNode().id());
    assertEquals(12, follower.targetPose().getRotation().getDegrees(), 1e-9);
    follower.calculate(pose(-2, 0, 12), speeds);
    assertEquals("finish", follower.targetNode().id());
    follower.calculate(pose(-1, 0, 12), speeds);
    follower.calculate(pose(-1.5, 0, 12), speeds);
    follower.calculate(pose(-0.5, 0, 12), speeds);
    follower.calculate(pose(0, 0, 12), speeds);
    assertFalse(follower.isFinished());
    follower.calculate(pose(0, 0, 90), speeds);
    assertTrue(follower.isFinished());
    assertEquals(List.of("rootTarget", "finishTarget", "midpoint", "atFinish"), events);
  }

  @Test
  void firstEligibleBranchWinsAndPointTowardsUsesLivePose() throws Exception {
    var path = PathPlannerPath.fromFile(fixture("paths/Branching.path"));
    var events = new ArrayList<String>();
    var follower =
        new PathFollower(path, pose(-2, 0, 0), new ChassisVelocities(), name -> true, events::add);
    var first = follower.calculate(pose(-2, 0, 0), new ChassisVelocities());
    assertEquals(5 / Math.sqrt(5), first.vx, 1e-8);
    assertEquals(2.5 / Math.sqrt(5), first.vy, 1e-8);
    assertEquals(5 * Math.PI / 3, first.omega, 1e-8);
    assertEquals(List.of("rootTarget", "pickupTarget"), events);
    assertEquals("pickup", follower.targetNode().id());
    assertEquals(60, follower.targetPose().getRotation().getDegrees(), 1e-9);
    var request = follower.calculate(pose(0, 1, 0), new ChassisVelocities());
    assertEquals(105, follower.targetPose().getRotation().getDegrees(), 1e-9);
    assertEquals(5 * Math.toRadians(105), request.omega, 1e-8);
  }

  @Test
  void zeroAngularLimitsAndCompletedTicksProduceFiniteOutputs() {
    var waypoint =
        Waypoint.pose(
            new Translation2d(1, 0), Rotation2d.fromDegrees(90), new Waypoint.Limits(2, 0, 0));
    var follower =
        new PathFollower(
            PathPlannerPath.fromWaypoints(List.of(waypoint)),
            pose(0, 0, 0),
            new ChassisVelocities(),
            name -> false,
            name -> {});
    var request = follower.calculate(pose(0, 0, 0), new ChassisVelocities());
    assertEquals(2, request.vx, 1e-9);
    assertEquals(0, request.omega, 1e-9);
    assertFalse(follower.isFinished());
    var stopped = follower.calculate(pose(1.05, 0, 90), new ChassisVelocities());
    assertEquals(0, stopped.vx, 1e-9);
    assertEquals(0, stopped.vy, 1e-9);
    assertTrue(follower.isFinished());
    assertEquals(0, follower.calculate(pose(0, 0, 0), new ChassisVelocities()).vx, 1e-9);
  }

  @Test
  void draftsAndCyclesCannotRunAndParallelEdgesKeepTheirOrder() {
    var wp = Waypoint.translation(Translation2d.ZERO, Waypoint.Limits.DEFAULT);
    var a = new PathNode("a", wp, EndTolerance.DEFAULT);
    var b = new PathNode("b", wp, EndTolerance.DEFAULT);
    var ab = new PathBranch("ab", "a", "b", new Distance(0.1), List.of());
    var ab2 = new PathBranch("ab2", "a", "b", new Condition("override"), List.of());
    assertThrows(
        IllegalArgumentException.class, () -> new PathPlannerPath(List.of(a, b), List.of()));
    assertThrows(
        IllegalArgumentException.class, () -> new PathPlannerPath(List.of(a), List.of(ab)));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new PathPlannerPath(
                List.of(a, b),
                List.of(ab, new PathBranch("ba", "b", "a", new Distance(1), List.of()))));
    var path = new PathPlannerPath(List.of(b, a), List.of(ab2, ab));
    assertEquals(a, path.root());
    assertEquals(List.of(ab2, ab), path.outgoing("a"));
  }

  @Test
  void autoInterruptsImmediatelyAndEndsChildrenOnlyOnce() throws Exception {
    var graph = AutoGraph.fromFile(fixture("autos/Branching.auto"));
    assertTrue(graph.startingPoseInitialized());
    assertEquals(0.5, graph.startingPose().getRotation().getRadians(), 1e-8);
    assertEquals(Set.of("abort"), graph.conditionNames());
    var done = new AtomicBoolean(false);
    var calls = new ArrayList<String>();
    AutoRunner.Actions actions =
        new AutoRunner.Actions() {
          public void start(AutoGraph.AutoNode n) {
            calls.add("start " + n.name());
          }

          public boolean isFinished() {
            return done.get();
          }

          public void end(boolean interrupted) {
            calls.add("end " + interrupted);
          }
        };
    var runner = new AutoRunner(graph, name -> true, calls::add, actions);
    runner.start();
    runner.advance();
    assertEquals(
        List.of("autoStarted", "start Branching", "end true", "aborted", "stopping", "start Stop"),
        calls);
    done.set(true);
    runner.advance();
    runner.interrupt();
    assertTrue(runner.isFinished());
    assertEquals(7, calls.size());
    assertEquals("end false", calls.getLast());

    var waitForSignal =
        new AutoGraph(
            graph.nodes().subList(0, 2),
            List.of(graph.branches().getFirst()),
            graph.startingPose(),
            false);
    var signal = new AtomicBoolean();
    runner = new AutoRunner(waitForSignal, name -> signal.get(), calls::add, actions);
    calls.clear();
    runner.start();
    runner.advance();
    runner.advance();
    assertFalse(runner.isFinished());
    assertFalse(runner.isChildRunning());
    assertEquals(List.of("autoStarted", "start Branching", "end false"), calls);
    signal.set(true);
    runner.advance();
    assertTrue(runner.isChildRunning());
    assertEquals("start Stop", calls.getLast());
  }

  @Test
  void pathfindingUsesCenteredGridAndReturnsGraph(@TempDir Path dir) throws Exception {
    var grid = dir.resolve("navgrid.json");
    java.nio.file.Files.writeString(
        grid,
        """
        {"field_size":{"x":5,"y":3},"nodeSizeMeters":1,
         "grid":[[false,false,false,false,false],[false,false,true,false,false],[false,false,false,false,false]]}
        """);
    var planner = new LocalADStar(grid.toFile());
    planner.setStartPosition(new Translation2d(-2, 0));
    planner.setGoalPosition(new Translation2d(2, 0));
    var path = awaitPath(planner);
    assertEquals(-2, path.root().waypoint().position().getX(), 1e-8);
    assertTrue(path.nodes().stream().anyMatch(n -> Math.abs(n.waypoint().position().getY()) >= 1));
    assertEquals(2, path.nodes().getLast().waypoint().position().getX(), 1e-8);
    planner.setStartPosition(new Translation2d(2.1, 0));
    planner.setGoalPosition(new Translation2d(2.2, 0));
    var shortPath = awaitPath(planner);
    assertEquals(2.2, shortPath.nodes().getLast().waypoint().position().getX(), 1e-8);

    planner.setStartPosition(new Translation2d(-99, 0));
    planner.setGoalPosition(new Translation2d(2, 0));
    waitForResult(planner);
    assertNull(planner.getCurrentPath(new PathConstraints(2, 2, 3, 4), Rotation2d.ZERO));
    planner.setStartPosition(new Translation2d(-2, 0));
    assertNotNull(awaitPath(planner));
  }

  @Test
  void pathfindingSimplificationRespectsDiagonalCornerObstacles(@TempDir Path dir)
      throws Exception {
    var grid = dir.resolve("navgrid.json");
    java.nio.file.Files.writeString(
        grid,
        """
        {"field_size":{"x":3,"y":3},"nodeSizeMeters":1,
         "grid":[[false,true,false],[false,false,false],[false,false,false]]}
        """);
    var planner = new LocalADStar(grid.toFile());
    planner.setStartPosition(new Translation2d(-1, -1));
    planner.setGoalPosition(new Translation2d(1, 1));
    var path = awaitPath(planner);
    assertTrue(path.nodes().size() >= 3, "An exact diagonal would clip the blocked side cell");
    assertTrue(
        path.nodes().get(1).waypoint().position().getY()
            > path.nodes().get(1).waypoint().position().getX());
  }

  @Test
  void malformedGridDoesNotLeavePartialDimensionsOrObstacles(@TempDir Path dir) throws Exception {
    var grid = dir.resolve("navgrid.json");
    java.nio.file.Files.writeString(
        grid,
        """
        {"field_size":{"x":2,"y":2},"nodeSizeMeters":1,
         "grid":[[true,true],[true,"malformed"]]}
        """);
    var planner = new LocalADStar(grid.toFile());
    planner.setStartPosition(Translation2d.ZERO);
    planner.setGoalPosition(new Translation2d(2, 0));
    var path = awaitPath(planner);
    assertEquals(2, path.nodes().size());
    assertEquals(2, path.nodes().getLast().waypoint().position().getX(), 1e-8);

    planner.setGoalPosition(new Translation2d(100, 0));
    waitForResult(planner);
    assertNull(planner.getCurrentPath(new PathConstraints(2, 2, 3, 4), Rotation2d.ZERO));
    Thread.sleep(50);
    assertFalse(
        planner.isNewPathAvailable(), "An invalid request publishes a single no-route result");
    planner.setGoalPosition(new Translation2d(1, 0));
    assertEquals(1, awaitPath(planner).nodes().getLast().waypoint().position().getX(), 1e-8);
  }

  private static PathPlannerPath awaitPath(LocalADStar planner) throws InterruptedException {
    waitForResult(planner);
    var path = planner.getCurrentPath(new PathConstraints(2, 2, 3, 4), Rotation2d.ZERO);
    assertNotNull(path);
    return path;
  }

  private static void waitForResult(LocalADStar planner) throws InterruptedException {
    long deadline = System.nanoTime() + 2_000_000_000L;
    while (!planner.isNewPathAvailable() && System.nanoTime() < deadline) Thread.sleep(2);
    assertTrue(planner.isNewPathAvailable());
  }
}
