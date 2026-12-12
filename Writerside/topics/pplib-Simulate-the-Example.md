# Run the example in simulation

The example projects come with two paths, an auto, and a simulated four-module drivetrain. They build against PathPlannerLib in the same checkout. Download or clone the repository containing the examples, then open a terminal in the project directory for your command framework. [Example projects](https://github.com/mjansen4857/pathplanner/tree/93273f0c0aae3a14ebc0a84212963473dfca0e75/examples)

| Project directory | Command |
| --- | --- |
| `examples/java` (Commands V2) | `./gradlew run` |
| `examples/java-v3` (Commands V3) | `./gradlew run` |
| `examples/cpp` (Commands V2) | `./gradlew simulateNative -Ptoolchain-optional-systemCore` |

Use JDK 25 for the Java projects or the matching WPILib native toolchain for C++. On Windows, use `gradlew.bat`.

## Follow the pickup routine

1. Start simulation with the command above.
2. In the simulated Driver Station, select **Autonomous** and enable the robot.
3. Watch the robot on Field2d. The **Halfway** event prints a message during the pickup path. At the end of that path, the auto runs the **Collect** command before driving the scoring path.

## Try both teleop branches

Disable the robot, select **Teleop**, and enable it. This starts a [path built in robot code](pplib-Create-a-Path-On-the-fly.md). By default the robot takes the right branch. Disable the robot again, turn on the **Take left teleop route** tunable, and re-enable Teleop to take the other route. Both routes emit **TeleopMidpoint** and meet at the same finish waypoint.
