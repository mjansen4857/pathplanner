# Generate swerve setpoints

The [path following commands](pplib-Follow-a-Single-Path.md) already generate a setpoint on each drive update. Use Core's `SwerveSetpointGenerator` directly to apply the same steering, wheel speed, torque, and traction limits to another source of robot-relative velocities, such as driver input.

## Initialize the generator

Use the [robot configuration](Robot-Config.md) and your module's maximum steering speed. At the start of control, seed the previous setpoint with measured chassis velocities, measured module velocities and angles, and zero feedforwards. Keep the generator and previous setpoint between updates. The examples use the measurements and output from [Configure a swerve drive](pplib-Configure-a-Swerve-Drive.md). The Java steering limit is 10 turns per second. In C++, `swerveDriveConfig` is your configured `SwerveDriveConfig`.

<tabs>
<tab title="Java">

```java
var generator = new SwerveSetpointGenerator(RobotConfig.fromGUISettings(), 10 * 2 * Math.PI);
var previous = new SwerveSetpoint(
    getRobotRelativeVelocities(), getMeasuredModuleVelocities(), DriveFeedforwards.zeros(4));
```

</tab>
<tab title="C++">

```c++
pathplanner::SwerveSetpointGenerator generator{swerveDriveConfig.config, swerveDriveConfig.maxSteerVelocity};
pathplanner::SwerveSetpoint previous{
    swerveDriveConfig.speeds(), swerveDriveConfig.modules(), pathplanner::DriveFeedforwards::zeros(4)};
```

</tab>
</tabs>

## Apply the outputs

Each drive update, pass the requested robot-relative `ChassisVelocities` from the driver controls to the generator. Keep the returned setpoint for the next update.

<tabs>
<tab title="Java">

```java
previous = generator.generateSetpoint(previous, requestedSpeeds, 0.020);
applySetpoint(previous);
```

</tab>
<tab title="C++">

```c++
previous = generator.generateSetpoint(previous, requestedSpeeds, swerveDriveConfig.loopPeriod);
swerveDriveConfig.output(previous);
```

</tab>
</tabs>

Each setpoint contains achievable robot-relative chassis velocities, a speed and angle per module, and matching drive feedforwards. All arrays use front-left, front-right, back-left, back-right order. Use the feedforward that matches your drive controller's input, such as torque current in amps or wheel force in newtons.

Pass the actual control period and continuous robot-relative speeds. The generator discretizes the speeds internally and uses the drivetrain model and available battery voltage to determine achievable linear acceleration.

## Limit linear acceleration

The path follower applies `PathConstraints` before it requests a setpoint. When calling `generateSetpoint` directly, you can supply a separate maximum linear acceleration. Java accepts a value in m/s² or a WPILib `LinearAcceleration`. C++ accepts an optional `wpi::units::meters_per_second_squared_t`. Omit this argument, as in the examples above, to use the drivetrain's physical limits alone.

For a 1.5 m/s² limit and a 20 ms loop, call `generator.generateSetpoint(previous, requestedSpeeds, 1.5, 0.020)` in Java or `generator.generateSetpoint(previous, requestedSpeeds, 1.5_mps_sq, 20_ms)` in C++. This limits the change in the linear velocity vector to 0.03 m/s per update, including while braking.
