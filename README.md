[![PathPlanner](https://github.com/mjansen4857/pathplanner/actions/workflows/pathplanner-ci.yaml/badge.svg)](https://github.com/mjansen4857/pathplanner/actions/workflows/pathplanner-ci.yaml)
[![codecov](https://codecov.io/gh/mjansen4857/pathplanner/branch/main/graph/badge.svg?token=RRJY4YR69W)](https://codecov.io/gh/mjansen4857/pathplanner)
[![PathPlannerLib](https://github.com/mjansen4857/pathplanner/actions/workflows/pplib-ci.yml/badge.svg)](https://github.com/mjansen4857/pathplanner/actions/workflows/pplib-ci.yml)

# PathPlanner
<a href="https://www.microsoft.com/en-us/p/frc-pathplanner/9nqbkb5dw909?cid=storebadge&ocid=badge&rtc=1&activetab=pivot:overviewtab"><img src="https://mjansen4857.com/badges/windows.svg" height=50></a>
&nbsp;&nbsp;&nbsp;

Download from the Microsoft Store to receive auto-updates for stable releases. Manual installs and pre-releases can be found [here](https://github.com/mjansen4857/pathplanner/releases).

## About

![The PathPlanner editor showing waypoints on the field and their graph](Writerside/images/path_editor.png)

PathPlanner lets FRC teams author autonomous routines for four-module swerve robots. Draw a graph of waypoints, choose how each transition is triggered, and preview each route on the field. An auto can combine paths with commands from the robot project.

Open a robot project with the [GUI getting started guide](Writerside/topics/gui-Getting-Started.md), then [edit a path](Writerside/topics/gui-Editing-Paths.md) or [assemble an auto](Writerside/topics/gui-Editing-Autos.md).

## Robot libraries

| Vendordep | Languages | Use |
| --- | --- | --- |
| [PathPlannerLibCore](https://3015rangerrobotics.github.io/pathplannerlib/PathPlannerLibCore.json) | Java, C++ | Load and construct graphs, run a holonomic follower, calculate swerve setpoints, and plan routes using synchronous A*. |
| [PathPlannerLibCommandsV2](https://3015rangerrobotics.github.io/pathplannerlib/PathPlannerLibCommandsV2.json) | Java, C++ | Follow paths, run autos, and bind events with WPILib Commands V2. |
| [PathPlannerLibCommandsV3](https://3015rangerrobotics.github.io/pathplannerlib/PathPlannerLibCommandsV3.json) | Java | Run graph autos and bind events on a WPILib Commands V3 scheduler. |

Install Core, the Commands V2 or V3 library for your framework, and the matching WPILib Commands vendordep. Core can also be installed on its own. The graph libraries read files authored by the GUI in format `2027.1` and later compatible versions.

See how to [install the library](Writerside/topics/pplib-Getting-Started.md), [configure a swerve drive](Writerside/topics/pplib-Configure-a-Swerve-Drive.md), and [run an auto](Writerside/topics/pplib-Build-an-Auto.md). The [robot examples](examples) include Java Commands V2 and V3 and C++ Commands V2 projects.

## Build the GUI

Install Flutter 3.50.4 or later with desktop support and run `flutter pub get` from the repository root. Build on the target platform. [Flutter installation](https://docs.flutter.dev/install)

| Platform | Build command | Release output |
| --- | --- | --- |
| Windows (x64) | `flutter build windows` | `build/windows/x64/runner/Release/` |
| macOS | `flutter build macos` | `build/macos/Build/Products/Release/PathPlanner.app` |
| Linux (x64) | `flutter build linux` | `build/linux/x64/release/bundle/` |

For development, use `flutter run -d windows`, `flutter run -d macos`, or `flutter run -d linux`.
