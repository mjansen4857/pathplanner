# Follow a single path

Use `followPath(path)` to run one path in autonomous or teleop. The command starts at the robot's measured pose and drives toward the root waypoint.

The follower uses the active waypoint's maximum linear speed, angular speed and angular acceleration. Set these limits in the GUI or [on each waypoint in robot code](pplib-Create-a-Path-On-the-fly.md#set-waypoint-limits).

## Load and follow a saved path

The path named `Pickup` deploys as `pathplanner/paths/Pickup.path`. Pass only `Pickup` to the loader. Register any branch conditions before calling `followPath`. Create `builder` once during robot setup, after initializing the drivetrain. [Drivetrain setup](pplib-Configure-a-Swerve-Drive.md).

<tabs>
<tab title="Java Commands V2">

```java
var builder = new PathPlannerCommands(
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    drivetrain);       // Subsystem the scheduler reserves for driving
var pickup = PathPlannerPath.fromPathFile("Pickup");
var command = builder.followPath(pickup);
```

</tab>
<tab title="C++ Commands V2">

```c++
pathplanner::PathPlannerCommands builder{
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    {&drivetrain}};    // Subsystem the scheduler reserves for driving
auto pickup = pathplanner::PathPlannerPath::fromPathFile("Pickup");
auto command = builder.followPath(pickup);
```

</tab>
<tab title="Java Commands V3">

```java
var builder = new PathPlannerCommands(
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    drivetrain);       // WPILib Mechanism shared by your driving commands
var pickup = PathPlannerPath.fromPathFile("Pickup");
var command = builder.followPath(pickup);
```

</tab>
</tabs>

Schedule `command` with your command scheduler or bind it to a controller button. At initialization the follower samples the alliance flip setting, measured pose, chassis velocities and module states. To compute a route around obstacles on the approach to the root, see [Pathfinding](pplib-Pathfinding.md).

## How the robot chooses its target

A **Pose** waypoint requests its saved heading. A **Translation** waypoint holds the heading measured when it becomes the target. A **Point Towards** waypoint tracks the bearing from the robot's current position to the specified field point, plus its rotation offset. Its unprofiled option applies rotation feedback directly.

Set translation, cross-track, and rotation PID gains once on your drivetrain to use them for every path command. [Tune path following](pplib-Configure-a-Swerve-Drive.md#tune-path-following).

On each update, the follower checks the active waypoint's outgoing branches in their saved order and takes the first eligible one.

- A **Distance** branch becomes eligible inside its handoff radius or when the robot's projected progress along the incoming segment passes the corresponding threshold. The handoff distance is measured relative to the waypoint the robot is leaving.
- A **Condition** branch becomes eligible as soon as its registered Boolean supplier returns true. This can change the target before the robot reaches the waypoint. See [Branch conditions](pplib-Branch-Conditions.md).

At a waypoint with no outgoing branches, the path finishes when the robot is within both its position and heading tolerances. When the command finishes or is interrupted, it requests zero wheel speeds and drive feedforwards while preserving the measured steering angles.
