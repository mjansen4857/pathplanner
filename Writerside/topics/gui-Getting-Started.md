# Getting started with the GUI

PathPlanner lets you draw and preview paths for a four-module swerve robot. A path connects waypoints with branches. An auto connects paths and robot commands into a routine.

## Install PathPlanner

Download from
the [Microsoft Store](https://www.microsoft.com/en-us/p/frc-pathplanner/9nqbkb5dw909?cid=storebadge&ocid=badge&rtc=1&activetab=pivot:overviewtab)
to receive auto-updates for stable releases. Manual installs and pre-releases can be
found [here](https://github.com/mjansen4857/pathplanner/releases).

If using one of the manual installs released on GitHub, the app will still notify you when new updates are released.

## Open your robot project

1. Launch PathPlanner and select **Open Robot Project**.
2. Select the root folder of your robot code project. In a Gradle project, this is the folder containing `build.gradle`.
3. Open the menu in the upper left and choose **Settings**. Use **Robot Config** to enter your robot and module measurements, then choose your field image under **App Settings**. See [Robot configuration](Robot-Config.md) and [GUI settings](gui-Settings.md).

PathPlanner creates `src/main/deploy/pathplanner/` in projects with a `build.gradle` file at the root. For other project layouts, it uses `deploy/pathplanner/`. The `paths/` and `autos/` folders inside hold the files you edit in the GUI. Include the `pathplanner/` directory when you commit or deploy the robot project.

## Open your first path

A new project starts with **Example Path**, which contains two connected waypoints. Click its field preview in the left pane of the project browser, or click **Edit** in compact view. To create another path, use **Add new path** (+) in that pane. See [Editing paths](gui-Editing-Paths.md).

To combine paths into a routine, use **Add new auto** (+) in the right pane and open the new card. See [Editing autos](gui-Editing-Autos.md). To run the routine on the robot, [install PathPlannerLib](pplib-Getting-Started.md).
