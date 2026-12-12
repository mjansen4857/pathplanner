# Build and run an auto

An auto runs the path or external command at its root, then follows the graph's branches. For example, the supplied `Example Auto` follows `Pickup`, runs the external command `Collect`, then follows `Score`.

## Load a routine

The builder loads the auto and its paths from the robot’s deploy directory. Register the names the routine uses during robot setup, including `Collect` for `Example Auto`. See [External commands](pplib-Named-Commands.md) and [Branch conditions](pplib-Branch-Conditions.md).

Pass the auto name without the `.auto` extension. By default the robot starts from live odometry. Pass `true`, as below, to reset odometry when the auto starts if the auto file contains an initialized starting pose. The builder uses the same alliance flip for that pose and all paths in the run.

Create `builder` once during robot setup, after initializing the drivetrain. [Drivetrain setup](pplib-Configure-a-Swerve-Drive.md).

<tabs>
<tab title="Java Commands V2">

```java
var builder = new PathPlannerCommands(
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    drivetrain);       // Subsystem the scheduler reserves for driving
var autonomous = builder.auto("Example Auto", true);
```

</tab>
<tab title="C++ Commands V2">

```c++
pathplanner::PathPlannerCommands builder{
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    {&drivetrain}};    // Subsystem the scheduler reserves for driving
auto autonomous = builder.buildAuto("Example Auto", true);
```

</tab>
<tab title="Java Commands V3">

```java
var builder = new PathPlannerCommands(
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    drivetrain);       // WPILib Mechanism shared by your driving commands
var autonomous = builder.auto("Example Auto", true);
```

</tab>
</tabs>

Build the command during setup and handle `IOException` in Java. Schedule `autonomous` in autonomous initialization, run the WPILib scheduler in robot periodic, and cancel the command on autonomous exit.

## Branches and completion

A **Finished** branch is eligible once the active path or command finishes. A **Condition** branch is eligible whenever its supplier returns true, even while the node is running. The auto takes the first eligible branch in saved order and interrupts the active child if it is still running. Branch events fire on traversal, followed by the new node's events. See [Event triggers](pplib-Triggers.md).

If a node finishes and all of its outgoing branches are waiting on conditions, the auto keeps checking them. A node with no outgoing branches ends the auto once its child finishes. An empty auto finishes immediately.

## Select a routine on the dashboard (Commands V2)

Use `buildAutoChooser` to create a WPILib `Selectable` for all deployed autos. Register their bindings before building the chooser. Keep the chooser as a robot or container field for as long as it is published. The chooser includes a **None** command and uses it as the default if the named default auto is absent.

<tabs>
<tab title="Java Commands V2">

```java
var builder = new PathPlannerCommands(
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    drivetrain);       // Subsystem the scheduler reserves for driving
var chooser = builder.buildAutoChooser("Example Auto", true);
Tunables.publish("Autonomous", chooser);
```

</tab>
<tab title="C++ Commands V2">

```c++
pathplanner::PathPlannerCommands builder{
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Command, condition, and event bindings for this robot
    {&drivetrain}};    // Subsystem the scheduler reserves for driving
auto chooser = builder.buildAutoChooser("Example Auto", true);
wpi::tunables::Publish("Autonomous", chooser);
```

</tab>
</tabs>

At autonomous initialization, schedule the command from `chooser.getSelected()` (C++ `chooser.GetSelected().lock()`) if present. Keep it so you can cancel it on autonomous exit.
