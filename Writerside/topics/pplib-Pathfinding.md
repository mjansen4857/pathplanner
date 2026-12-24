# Pathfinding

Use `pathfindToPose` to drive from the robot's measured pose to a target pose. Use `pathfindThenFollowPath` to plan an approach to a saved path. The default planner, `GridPathfinder`, runs A* synchronously on the robot thread and turns the route into waypoints.

Deploy `pathplanner/navgrid.json` from the [Navigation Grid editor](gui-Navigation-Grid-Editor.md) with the robot project. A missing or malformed file gives the planner an empty grid. Mark enough space around obstacles for the bumpers, since blocked cells describe where the robot's center must stay clear.

## Drive to a pose

The goal is an **absolute, field-centered pose**. Supply the destination for the alliance you intend to drive on. `GridPathfinder` uses the requested heading for every pose waypoint, including detours and replans. The robot can start turning immediately and only needs to meet the heading tolerance at the destination.

Both pathfinding commands require `PathConstraints`. The examples below set the maximum linear speed to 3 m/s, angular speed to 540°/s and angular acceleration to 720°/s². The drivetrain's physical limits still apply.

Create `builder` once during [drivetrain setup](pplib-Configure-a-Swerve-Drive.md). Creating the first pathfinding command loads the grid and prepares the planner. To keep this cost outside the drive loop, create your commands during robot setup or call `Pathfinding.ensureInitialized()` in Java or `pathplanner::Pathfinding::ensureInitialized()` in C++. Schedule the returned command with your command scheduler.

<tabs>
<tab title="Java Commands V2">

```java
var builder = new PathPlannerCommands(
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    drivetrain);       // Subsystem the scheduler reserves for driving
var goal = new Pose2d(-3.0, 1.0, Rotation2d.fromDegrees(90));
var limits = new PathConstraints(3.0, Math.toRadians(540), Math.toRadians(720));
var command = builder.pathfindToPose(goal, limits);
```

</tab>
<tab title="C++ Commands V2">

```c++
pathplanner::PathPlannerCommands builder{
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    {&drivetrain}};    // Subsystem the scheduler reserves for driving
wpi::math::Pose2d goal{-3_m, 1_m, wpi::math::Rotation2d{90_deg}};
pathplanner::PathConstraints limits{3_mps, 540_deg_per_s, 720_deg_per_s_sq};
auto command = builder.pathfindToPose(goal, limits);
```

</tab>
<tab title="Java Commands V3">

```java
var builder = new PathPlannerCommands(
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    drivetrain);       // WPILib Mechanism shared by your driving commands
var goal = new Pose2d(-3.0, 1.0, Rotation2d.fromDegrees(90));
var limits = new PathConstraints(3.0, Math.toRadians(540), Math.toRadians(720));
var command = builder.pathfindToPose(goal, limits);
```

</tab>
</tabs>

## Set motion limits and ending tolerance

The planner accepts moves of any length, including two positions in the same cell. The command finishes when **both** position and heading are within tolerance. The defaults are **10 cm and 2°**. A 5 cm move with unchanged heading can finish immediately. To require that move, use a tighter distance tolerance. A heading change at the same position lets the robot turn in place.

Pass the maximum linear speed, angular speed and angular acceleration to `PathConstraints`, in that order. Java accepts three numbers in m/s, rad/s and rad/s² or the corresponding WPILib unit types.

These examples use a 1 cm position tolerance and a 2° heading tolerance. The same settings apply to each replan.

<tabs>
<tab title="Java Commands V2 and V3">

```java
var limits = new PathConstraints(2.0, Math.PI, 2 * Math.PI);
var tolerance = new PathPlannerPath.EndTolerance(0.01, Math.toRadians(2));
var command = builder.pathfindToPose(goal, limits, tolerance);
```

</tab>
<tab title="C++ Commands V2">

```c++
pathplanner::PathConstraints limits{2_mps, 180_deg_per_s, 360_deg_per_s_sq};
pathplanner::EndTolerance tolerance{0.01_m, 2_deg};
auto command = builder.pathfindToPose(goal, limits, tolerance);
```

</tab>
</tabs>

Omit the final argument to use the default ending tolerance, as in `builder.pathfindToPose(goal, limits)`.

## Blocked starts and goals

Free endpoints keep their exact field coordinates. For a blocked endpoint, the planner selects the nearest free cell center by straight-line distance from the requested position.

- If the start is blocked, the selected center becomes the first waypoint. The robot must leave the blocked area to reach it.
- If the goal is blocked, the route ends at the selected center with the requested heading. The ending tolerance applies there.
- If no free cell exists or the selected endpoints are disconnected, the search fails. The planner never substitutes a farther, reachable cell.

## Join an authored path

Load the saved path and pass it to `pathfindThenFollowPath`. The required constraints and optional ending tolerance apply only to the approach, including any replans. Once the follower starts the saved path, it uses that path's waypoint limits and ending tolerances.

<tabs>
<tab title="Java Commands V2 and V3">

```java
var pickup = PathPlannerPath.fromPathFile("Pickup");
var command = builder.pathfindThenFollowPath(pickup, limits, tolerance);
```

</tab>
<tab title="C++ Commands V2">

```c++
auto pickup = pathplanner::PathPlannerPath::fromPathFile("Pickup");
auto command = builder.pathfindThenFollowPath(pickup, limits, tolerance);
```

</tab>
</tabs>

The command applies the drivetrain's alliance flip to the path before planning to its first waypoint. If that waypoint is blocked, the approach ends at the nearest free cell center.

**The follower then starts the original path even if its first waypoint is still blocked.** The robot may enter blocked cells once the authored path takes over. Its waypoints, events and tolerances control the rest of the run.

## Update obstacles during a run

Call `setDynamicObstacles` on the robot thread with a list of rectangles and the robot's current field translation. Each rectangle uses two opposite corners in field-centered coordinates. Include bumper clearance. Each call replaces the dynamic list and preserves the fixed grid. Pass an empty list to clear all dynamic obstacles.

The planner initializes automatically, including when you supply obstacles before the first command. To load the navgrid during robot setup, call `Pathfinding.ensureInitialized()` in Java or `pathplanner::Pathfinding::ensureInitialized()` in C++.

These examples use the robot's latest measured pose as `currentPose`.

<tabs>
<tab title="Java Commands V2 and V3">

```java
Pathfinding.setDynamicObstacles(
    List.of(Pair.of(new Translation2d(1, -1), new Translation2d(2, 0))),
    currentPose.getTranslation());
```

Import `com.pathplanner.lib.pathfinding.Pathfinding`, `java.util.List` and `org.wpilib.util.Pair`.

</tab>
<tab title="C++ Commands V2">

```c++
pathplanner::Pathfinding::setDynamicObstacles(
    {{{1_m, -1_m}, {2_m, 0_m}}}, currentPose.Translation());
```

Include `"pathplanner/lib/pathfinding/Pathfinding.h"`.

</tab>
</tabs>

On the next command update, the planner checks the latest occupied cells against the remaining route. If the route is blocked or the goal moves to a different cell, the planner replaces the route. If the requested goal clears during the approach, the planner targets it again.

When the current route is still valid and the goal is unchanged, the planner switches only if the new route saves at least one cell width (30 cm on the default grid). This avoids resetting the follower for small improvements. Identical occupancy updates do not trigger a search.

## Handle a failed search

If the initial search or a replan finds no route, the command stops the drivetrain and ends. It skips any preplanned continuation. Clearing the obstacle later will not restart the command. Schedule another command to try again.

## Existing and custom planners

The deprecated `LocalADStar` class uses the same synchronous search as `GridPathfinder`. Use `Pathfinding.setPathfinder` in Java or `pathplanner::Pathfinding::setPathfinder` in C++ to install a custom `Pathfinder`.

For direct use, submit the start, goal and any obstacle updates on the robot thread. When `isNewPathAvailable()` returns true, call `getCurrentPath(constraints, heading)` once to consume the latest request. The default planner runs the search at that point.

A null result after a positive availability check means no route exists. A false availability check means there is no new result to consume.
