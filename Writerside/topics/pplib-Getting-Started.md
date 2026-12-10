# Getting Started

## Install PathPlannerLib

<tabs>
<tab title="Java/C++">

For a 2027 robot project, open the WPILib Vendor Dependency Manager in VS Code and choose **Install New Libraries (online)**. These manifests use WPILib 2027.0.0-alpha-8. Select the libraries for your robot language and command framework.

| Library | Languages | Manifest |
| --- | --- | --- |
| PathPlannerLibCore | Java, C++ | [Core vendordep](https://3015rangerrobotics.github.io/pathplannerlib/PathPlannerLibCore.json) |
| PathPlannerLibCommandsV2 | Java, C++ | [Commands V2 vendordep](https://3015rangerrobotics.github.io/pathplannerlib/PathPlannerLibCommandsV2.json) |
| PathPlannerLibCommandsV3 | Java | [Commands V3 vendordep](https://3015rangerrobotics.github.io/pathplannerlib/PathPlannerLibCommandsV3.json) |

Install Core for graph loading, the path follower, swerve setpoints, and AD* pathfinding. For command-based robots, also install the PathPlanner adapter for your command framework and the corresponding WPILib Commands vendordep listed in that adapter's requirements.

### Migrating a Java or C++ robot project

1. Remove the monolithic PathPlannerLib vendordep when you install its replacements.
2. Recreate legacy Bézier paths and command-tree autos in the graph editor. The robot reads GUI graph files at version `2027.1` or later, under `src/main/deploy/pathplanner/paths` and `src/main/deploy/pathplanner/autos`.
3. Set the robot model in GUI settings. Supply odometry in the GUI's field-centered coordinates, robot-relative velocity, and measured swerve module states in front-left, front-right, back-left, back-right order. Apply the generated setpoint and feedforwards using the same module order.
4. Register external command factories and live Boolean conditions in a bindings object. Attach event handlers to the named triggers. Choose whether the auto should reset the robot to its saved starting pose.

The robot examples show each supported combination. See [running a graph on the robot](pplib-Graph-Robot-API.md).

**Legacy Versions**

The following legacy PathPlannerLib json files can be used to install the last release from previous years for
compatibility with old robot code projects.

<br/>

<u>2025:</u>
```text
https://3015rangerrobotics.github.io/pathplannerlib/PathplannerLib2025.json
```

<br/>

<u>2024:</u>
```text
https://3015rangerrobotics.github.io/pathplannerlib/PathplannerLib2024.json
```

<br/>

<u>2023:</u>
```text
https://3015rangerrobotics.github.io/pathplannerlib/PathplannerLib2023.json
```

<br/>

<u>2022:</u>
```text
https://3015rangerrobotics.github.io/pathplannerlib/PathplannerLib2022.json
```

</tab>
<tab title="Python">

The Python version is compatible with RobotPy and available to install from PyPI via the `pip` command

> **Warning**
>
> If using a RoboRIO 1, you must disable the NI webserver via `robotpy installer niweb disable` in order to ensure there
> is enough available memory.
>
> If you need to re-image your rio, you will need to re-enable the webserver.
>
{style="warning"}

<br/>

```text
pip install robotpy-pathplannerlib
```

**Beta Version**

<br/>

```text
pip install robotpy-pathplannerlib --pre
```

</tab>
<tab title="LabVIEW">

[https://github.com/jsimpso81/PathPlannerLabVIEW](https://github.com/jsimpso81/PathPlannerLabVIEW)

> **Unofficial Support**
>
> The LabVIEW version of PathPlannerLib is provided by a community member and is not officially supported. It may not
> have feature parity with the official library.
>
{style="note"}

</tab>
</tabs>
