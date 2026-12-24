# PathPlannerLib

The Gradle build produces three vendordeps. PathPlannerLibCore provides the graph model, loaders, path follower, swerve setpoint generator, and pathfinding in Java and C++. PathPlannerLibCommandsV2 provides WPILib Commands V2 integration in both languages. PathPlannerLibCommandsV3 provides WPILib Commands V3 integration for Java.

Install Core and the Commands V2 or V3 library for your framework, then configure your drivetrain. See [Install PathPlannerLib](../Writerside/topics/pplib-Getting-Started.md) and [Configure a swerve drive](../Writerside/topics/pplib-Configure-a-Swerve-Drive.md).

With the drivetrain configured, you can [follow a saved path](../Writerside/topics/pplib-Follow-a-Single-Path.md), [build an auto](../Writerside/topics/pplib-Build-an-Auto.md), or [create a path in robot code](../Writerside/topics/pplib-Create-a-Path-On-the-fly.md).

## Building from source

Run the Gradle wrapper from this directory. The Java build uses JDK 25. The native build uses the WPILib toolchain for the target platform.

```sh
./gradlew :core:build
./gradlew :commandsV2:build
./gradlew :commandsV3:build
```

Both command projects build against the Core sources in this checkout. Run `./gradlew build` to build and test all three.

## Running the examples locally

The examples build against PathPlannerLib in this checkout. Run these commands from the repository root to start the C++ simulator.

```sh
cd examples/cpp
./gradlew simulateNative -Ptoolchain-optional-systemcore
```

For Java, run `./gradlew run` from `examples/java` (Commands V2) or `examples/java-v3` (Commands V3). In the simulator, enable Autonomous to watch the robot follow the pickup and scoring paths on Field2d.

Enable Teleop to run the path built in robot code. It takes the right branch by default. Set the **Take left teleop route** tunable before enabling Teleop to try the other branch. Both routes emit a midpoint event and merge at the same finish.

Turn on **Run pathfinding example** before enabling Teleop to try pathfinding. The examples use the GUI's default Rebuilt navgrid. Each time you enable Teleop, the robot picks a random position and heading. The planner uses that heading at every waypoint and moves a blocked goal to the nearest free cell center.
