# PathPlannerLib

The Gradle build produces three vendordeps. PathPlannerLibCore provides the graph model, loaders, path follower, swerve setpoint generator, and pathfinding in Java and C++. PathPlannerLibCommandsV2 provides WPILib Commands V2 integration in both languages. PathPlannerLibCommandsV3 provides WPILib Commands V3 integration for Java.

Install Core and the adapter for your command framework. A robot using its own scheduler can use Core directly. See [installation and migration](../Writerside/topics/pplib-Getting-Started.md) and [running a graph on the robot](../Writerside/topics/pplib-Graph-Robot-API.md).

## Building from source

Run the Gradle wrapper from this directory. The Java build uses JDK 25. The native build uses the WPILib toolchain for the target platform.

```sh
./gradlew :core:build
./gradlew :commandsV2:build
./gradlew :commandsV3:build
```

Both command projects build against the Core sources in this checkout. Run `./gradlew build` to build and test all three. To stage an unpublished release locally, supply the desired artifact version, for example:

```sh
./gradlew stageRelease -PreleaseVersion=2027.1.0
```

The generated vendordep manifests are under `build/release`. The staged Maven repository is under `build/release/repo`. Native artifacts are built per platform and combined by the library release workflow.

## Running the examples locally

The examples build against PathPlannerLib in this checkout. Run these commands from the repository root to start the C++ simulator.

```sh
cd examples/cpp
./gradlew simulateNative -Ptoolchain-optional-systemCore
```

For Java, run `./gradlew run` from `examples/java` (Commands V2) or `examples/java-v3` (Commands V3). In the simulator, enable Autonomous to watch the robot follow the pickup and scoring paths on Field2d.

Enable Teleop to run the path built in robot code. It takes the right branch by default. Set the **Take left teleop route** tunable before enabling Teleop to try the other branch. Both routes emit a midpoint event and merge at the same finish.
