# Configure a swerve drive

Create a Core `SwerveDriveConfig` after your four modules and odometry are initialized. It connects the deployed robot model to measurements from the drivetrain and to the code that applies each setpoint. See [Robot configuration](Robot-Config.md).

## Connect the drivetrain

| Input or output | What to supply |
| --- | --- |
| Pose and reset callback | Read and reset odometry with `(0, 0)` at field center. If your estimator uses the lower-left field corner, subtract half the field length and width when reading the pose and add them back when resetting it. |
| Chassis velocity | Measured robot-relative `ChassisVelocities`. |
| Module velocities | Four measured wheel speeds and steering angles, ordered front left, front right, back left, back right. |
| Setpoint output | Send the four requested module states to the modules in that same order. The setpoint also contains robot-relative chassis velocities and per-module drive feedforwards. |
| Steering speed and loop period | Use your module's maximum steering speed and the interval between drive updates. The default interval is 20 ms. |
| Alliance flip | Return true to transform authored paths and auto starting poses to the other alliance side. The command samples this at the start of the path or auto. The default field symmetry rotates positions and headings 180 degrees around field center. |

Inside your drivetrain, connect the measurement and output methods described in the table. The method names below represent your robot’s odometry and module I/O. The example steering limit is 10 turns per second.

<tabs>
<tab title="Java">

```java
var swerveDriveConfig = new SwerveDriveConfig(
    RobotConfig.fromGUISettings(),         // Robot model from pathplanner/settings.json
    10 * 2 * Math.PI,                      // Example steering limit, in radians per second
    this::getPose,                         // Read the pose from drivetrain odometry
    this::resetPose,                       // Reset that same odometry to a field-centered pose
    this::getRobotRelativeVelocities,      // Measured chassis velocity in the robot frame
    this::getMeasuredModuleVelocities,     // Wheel speeds and angles in FL, FR, BL, BR order
    this::applySetpoint,                   // Send module states and feedforwards to the motors
    // Flip the authored route when driving on red.
    () -> MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED,
    new PathFollowerGains(
        new PIDConstants(4.0, 0.0, 0.0),   // Translation
        new PIDConstants(2.0, 0.0, 0.0),   // Cross-track correction
        new PIDConstants(5.0, 0.0, 0.0))); // Rotation
```

</tab>
<tab title="C++">

```c++
pathplanner::SwerveDriveConfig swerveDriveConfig{
    .config = pathplanner::RobotConfig::fromGUISettings(),
    // Read and reset field-centered odometry in your drive subsystem.
    .pose = [this] { return getPose(); },
    .resetPose = [this](auto pose) { resetPose(pose); },
    // Read robot-relative chassis velocity and module states in FL, FR, BL, BR order.
    .speeds = [this] { return GetRobotRelativeVelocities(); },
    .modules = [this] { return GetMeasuredModuleVelocities(); },
    // Send the generated module states and feedforwards to your motor controllers.
    .output = [this](const auto& setpoint) { ApplySetpoint(setpoint); },
    .shouldFlip = [] { return wpi::MatchState::GetAlliance() == wpi::Alliance::RED; },
    .maxSteerVelocity = 10_tps,
    .followerGains = {
        .translation = {4.0, 0.0, 0.0},
        .crossTrack = {2.0, 0.0, 0.0},
        .rotation = {5.0, 0.0, 0.0}}};
```

</tab>
</tabs>

## Tune path following

The examples above show the defaults. Each triple is ordered `kP`, `kI`, `kD`. Supply finite, nonnegative values. In Java, import `PathFollowerGains` and `PIDConstants` from `com.pathplanner.lib.config`. In C++, the swerve drive config header includes the gain types.

| Controller | What it controls |
| --- | --- |
| Translation | Converts remaining path distance in meters into forward speed in m/s. At a fork, the follower uses the shortest reachable route to an ending. |
| Cross-track | Converts signed distance from the current segment in meters into a lateral correction in m/s. The active waypoint's speed limit applies to the combined forward and lateral speed. |
| Rotation | Converts heading error in radians into angular velocity in rad/s. Profiled rotation tracks the waypoint’s angular motion profile. Unprofiled **Point Towards** tracks the requested heading directly using the same gains. |

These settings apply to paths, autos, and pathfinding on the robot. The GUI preview uses the default gains. For a scheduler period other than 20 ms, pass its duration in seconds after the gains in Java, or set `.loopPeriod` before `.followerGains` in the C++ initializer. The controllers use this period for their integral and derivative calculations.

## Create the command builder

Create one builder during robot setup using your existing `drivetrain`. Pass the `swerveDriveConfig` created above. The V2 drivetrain subsystem or V3 mechanism passed to its constructor is the scheduler requirement shared by all driving commands. Use that same object for teleop driving.

<tabs>
<tab title="Java Commands V2">

```java
var bindings = new AutoBindings();
var builder = new PathPlannerCommands(
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Maps command, condition, and event names to robot code
    drivetrain);       // Subsystem the scheduler reserves for driving
```

</tab>
<tab title="C++ Commands V2">

```c++
pathplanner::AutoBindings bindings;
pathplanner::PathPlannerCommands builder{
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Maps command, condition, and event names to robot code
    {&drivetrain}};    // Subsystem the scheduler reserves for driving
```

</tab>
<tab title="Java Commands V3">

```java
var bindings = new AutoBindings();
var builder = new PathPlannerCommands(
    swerveDriveConfig, // Config wired to your drivetrain’s odometry and module outputs
    bindings,          // Maps command, condition, and event names to robot code
    drivetrain);       // WPILib Mechanism shared by your driving commands
```

</tab>
</tabs>

Keep the drivetrain alive while its callbacks are in use. In Java, import `PathPlannerCommands` and `AutoBindings` from `com.pathplanner.lib.auto` for V2 or `com.pathplanner.lib.commandsv3` for V3. Java V3 uses the default scheduler unless you pass a scheduler to `AutoBindings`.

See [Build and run an auto](pplib-Build-an-Auto.md) for loading and scheduling a routine or [Follow a single path](pplib-Follow-a-Single-Path.md) for a path command.
