# PathPlanner

PathPlanner helps FRC teams build autonomous routines for four-module swerve robots. A **path** tells the robot which waypoint to drive toward and when to switch targets. An **auto** connects paths and robot commands. Either graph can branch on a live condition, such as whether the intake has collected a game piece.

<img src="../images/path_editor.png" alt="A pickup path on the field alongside its waypoint graph" border-effect="rounded" thumbnail="true"/>

## Draw and preview a routine

Open your robot project in the GUI and enter your drivetrain measurements. Draw a path, preview its branches on the field, then connect it to other steps in the auto editor. [GUI getting started](gui-Getting-Started.md) · [Robot configuration](Robot-Config.md) · [GUI guides](PathPlanner-GUI.topic)

## Run it on the robot

Install PathPlannerLib in your Java or C++ project, connect your odometry and modules, and load the saved path or auto by name. [Library installation](pplib-Getting-Started.md) · [Follow a single path](pplib-Follow-a-Single-Path.md) · [Library guides](PathPlannerLib.topic)
