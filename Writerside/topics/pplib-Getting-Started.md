# Install PathPlannerLib

PathPlannerLib runs paths and autos on four-module swerve robots. Install Core in your WPILib robot project, then add the Commands V2 or V3 library that matches your scheduler. A project with its own control loop can use Core alone.

## Install the vendor dependencies

Open the WPILib Vendor Dependency Manager in VS Code and choose **Install New Libraries (online)**. Enter the Core URL, then the URL for your Commands V2 or V3 library. The example projects use WPILib `2027.0.0-alpha-8`.

**Core** (Java and C++)

```text
https://3015rangerrobotics.github.io/pathplannerlib/PathPlannerLibCore.json
```

**PathPlannerLibCommandsV2** (Java and C++). Also install [WPILib Commands V2](https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2027.0.0-alpha-8/commandsv2/CommandsV2.json).

```text
https://3015rangerrobotics.github.io/pathplannerlib/PathPlannerLibCommandsV2.json
```

**PathPlannerLibCommandsV3** (Java). Also install [WPILib Commands V3](https://raw.githubusercontent.com/wpilibsuite/allwpilib/v2027.0.0-alpha-8/commandsv3/CommandsV3.json).

```text
https://3015rangerrobotics.github.io/pathplannerlib/PathPlannerLibCommandsV3.json
```

## Deploy a path with the robot project

1. Include the [robot configuration](Robot-Config.md) (`settings.json`), paths (`paths/<name>.path`) and any autos (`autos/<name>.auto`) under `src/main/deploy/pathplanner/`.
2. Build and deploy the project with WPILib. The graph loaders read format `2027.1` and later compatible files.
3. Connect your odometry and modules to the library, then load your saved path by name. See [Configure a swerve drive](pplib-Configure-a-Swerve-Drive.md) and [Follow a single path](pplib-Follow-a-Single-Path.md).
