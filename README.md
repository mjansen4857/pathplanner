[![PathPlanner](https://github.com/mjansen4857/pathplanner/actions/workflows/pathplanner-ci.yaml/badge.svg)](https://github.com/mjansen4857/pathplanner/actions/workflows/pathplanner-ci.yaml)
[![codecov](https://codecov.io/gh/mjansen4857/pathplanner/branch/main/graph/badge.svg?token=RRJY4YR69W)](https://codecov.io/gh/mjansen4857/pathplanner)
[![PathPlannerLib](https://github.com/mjansen4857/pathplanner/actions/workflows/pplib-ci.yml/badge.svg)](https://github.com/mjansen4857/pathplanner/actions/workflows/pplib-ci.yml)

# PathPlanner
<a href="https://www.microsoft.com/en-us/p/frc-pathplanner/9nqbkb5dw909?cid=storebadge&ocid=badge&rtc=1&activetab=pivot:overviewtab"><img src="https://mjansen4857.com/badges/windows.svg" height=50></a>
&nbsp;&nbsp;&nbsp;

Download from the Microsoft Store to receive auto-updates for stable releases. Manual installs and pre-releases can be found [here](https://github.com/mjansen4857/pathplanner/releases).

## About
![PathPlanner](https://github.com/user-attachments/assets/5b87c1a4-8fdb-4eb9-bf29-71f79a826a82)


PathPlanner lets FRC teams author autonomous routines for four-module swerve robots. Draw a graph of waypoints, choose how each transition is triggered, and preview each route on the field. An auto can combine paths with commands from the robot project.

## Robot libraries

| Vendordep | Languages | Use |
| --- | --- | --- |
| [PathPlannerLibCore](https://3015rangerrobotics.github.io/pathplannerlib/PathPlannerLibCore.json) | Java, C++ | Load and construct graphs, run a holonomic follower, calculate swerve setpoints, and plan routes using AD*. |
| [PathPlannerLibCommandsV2](https://3015rangerrobotics.github.io/pathplannerlib/PathPlannerLibCommandsV2.json) | Java, C++ | Follow paths, run autos, and bind events with WPILib Commands V2. |
| [PathPlannerLibCommandsV3](https://3015rangerrobotics.github.io/pathplannerlib/PathPlannerLibCommandsV3.json) | Java | Run graph autos and bind events on a WPILib Commands V3 scheduler. |

Use the WPILib vendor dependency manager to install the JSON for your command framework, Core, and the matching WPILib Commands vendordep. Core can also be installed on its own. The graph libraries read files authored by the GUI in format `2027.1` and later compatible versions.

See the [installation and migration guide](Writerside/topics/pplib-Getting-Started.md), the [graph API guide](Writerside/topics/pplib-Graph-Robot-API.md), or the [robot examples](examples). RobotPy documentation is available in the [Python API reference](https://pathplanner.dev/api/python/).

## How to build manually:
* [Install Flutter](https://flutter.dev/docs/get-started/install)
* Open the project in a terminal and run the following command: `flutter build <PLATFORM>`
   * Valid platforms are:
      * windows
      * macos
      * linux
* The built app will be located here:
    * Windows: `<PROJECT DIR>/build/windows/runner/Release`
    * macOS: `<PROJECT DIR>/build/macos/Build/Products/Release`
    * Linux: `<PROJECT DIR>/build/linux/x64/release/bundle`
* OR `flutter run` to run in debug mode
