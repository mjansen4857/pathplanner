# Pathfinding

Use pathfinding when the robot needs a route from its measured pose around obstacles. The default planner, Local AD*, searches the field grid in the background and turns its route into waypoints. Deploy `pathplanner/navgrid.json` with the robot project to supply the grid of fixed obstacles. A missing or malformed file gives the planner an empty grid.

## Drive to a pose

The goal is an **absolute, field-centered pose**. Supply the destination for the alliance you intend to drive on. The four limits below are linear speed, linear acceleration, angular speed, and angular acceleration, in that order.

Create `builder` once during robot setup, after initializing the drivetrain. [Drivetrain setup](pplib-Configure-a-Swerve-Drive.md). Java limits use meters and radians.

<tabs>
<tab title="Java Commands V2">

```java
var builder = new PathPlannerCommands(
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    drivetrain);       // Subsystem the scheduler reserves for driving
var limits = new PathConstraints(2.0, 1.5, Math.PI, 2 * Math.PI);
var goal = new Pose2d(-3.0, 1.0, Rotation2d.fromDegrees(90));
var command = builder.pathfindToPose(goal, limits);
```

</tab>
<tab title="C++ Commands V2">

```c++
pathplanner::PathPlannerCommands builder{
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    {&drivetrain}};    // Subsystem the scheduler reserves for driving
pathplanner::PathConstraints limits{2_mps, 1.5_mps_sq, 180_deg_per_s, 360_deg_per_s_sq};
wpi::math::Pose2d goal{-3_m, 1_m, wpi::math::Rotation2d{90_deg}};
auto command = builder.pathfindToPose(goal, limits);
```

</tab>
<tab title="Java Commands V3">

```java
var builder = new PathPlannerCommands(
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    drivetrain);       // WPILib Mechanism shared by your driving commands
var limits = new PathConstraints(2.0, 1.5, Math.PI, 2 * Math.PI);
var goal = new Pose2d(-3.0, 1.0, Rotation2d.fromDegrees(90));
var command = builder.pathfindToPose(goal, limits);
```

</tab>
</tabs>

Schedule the returned command. While it waits for a route, the drivetrain holds zero speed. When the planner supplies a route, the robot follows it and finishes at the goal heading. If the goal cell is blocked, the planner searches for a nearby free cell.

## Join an authored path

Load the saved path and pass it to `pathfindThenFollowPath` with the approach limits.

<tabs>
<tab title="Java Commands V2">

```java
var builder = new PathPlannerCommands(
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    drivetrain);       // Subsystem the scheduler reserves for driving
var limits = new PathConstraints(2.0, 1.5, Math.PI, 2 * Math.PI);
var pickup = PathPlannerPath.fromPathFile("Pickup");
var command = builder.pathfindThenFollowPath(pickup, limits);
```

</tab>
<tab title="C++ Commands V2">

```c++
pathplanner::PathPlannerCommands builder{
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    {&drivetrain}};    // Subsystem the scheduler reserves for driving
pathplanner::PathConstraints limits{2_mps, 1.5_mps_sq, 180_deg_per_s, 360_deg_per_s_sq};
auto pickup = pathplanner::PathPlannerPath::fromPathFile("Pickup");
auto command = builder.pathfindThenFollowPath(pickup, limits);
```

</tab>
<tab title="Java Commands V3">

```java
var builder = new PathPlannerCommands(
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    drivetrain);       // WPILib Mechanism shared by your driving commands
var limits = new PathConstraints(2.0, 1.5, Math.PI, 2 * Math.PI);
var pickup = PathPlannerPath.fromPathFile("Pickup");
var command = builder.pathfindThenFollowPath(pickup, limits);
```

</tab>
</tabs>

The command applies the drivetrain's alliance flip to the authored graph, plans to its root waypoint, then continues through the graph. The supplied limits apply to the approach. The authored waypoints control the rest of the run.

## Update obstacles during a run

Use `Pathfinding.setDynamicObstacles` in Java or `pathplanner::Pathfinding::setDynamicObstacles` in C++. Supply the current list of obstacle rectangles as pairs of opposite field-centered corners, plus the robot's current field translation. Each update replaces the dynamic obstacles. The deployed grid continues to supply fixed obstacles. If your code submits obstacles before starting a pathfinding command, call `Pathfinding.ensureInitialized()` (C++ `Pathfinding::ensureInitialized()`) first.
