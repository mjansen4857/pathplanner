# Editing waypoints

Click a waypoint on the field or its graph card to open its settings. **X Position (m)** and **Y Position (m)** locate the waypoint relative to the center of the field. Positive X points right and positive Y points up on the field image. The **Waypoint type** determines how the robot faces while driving toward that position.

| Waypoint type | Heading behavior | What to edit |
| --- | --- | --- |
| **Translation waypoint** | Holds the heading the robot had when this waypoint became active. | Set the position. |
| **Pose waypoint** | Turns toward a fixed field-relative heading. | Set **Heading (deg)** or drag the rotation handle on the field. Zero points along positive X. Positive angles turn counterclockwise. |
| **Point towards waypoint** | Continuously aims from the robot's current position toward a field target. | Set **Target X (m)** and **Target Y (m)**, or select the waypoint and drag the target on the field. **Rotation Offset (deg)** adds an angle to the bearing. |

## Aim at the same target through a turn

Place two connected **Point towards** waypoints along the route. Choose the field target on the first waypoint and enable **Inherit target from parent** on the second. Moving the shared target updates both waypoints. If several incoming branches come from point-towards waypoints, the editor inherits from the first such branch in the saved order.

Each waypoint keeps its own rotation offset. For example, use a 180° offset to aim the rear of the robot at the field target. By default, the heading controller uses the angular velocity and acceleration limits below as it turns. Enable **Unprofiled** to use direct rotation feedback while aiming.

## Set approach limits and end tolerances

Waypoints with **Use Default Constraints** enabled take their limits from the project settings. Turn it off to override maximum velocity (m/s), angular velocity (deg/s), and angular acceleration (deg/s²) for that waypoint. For example, reduce **Max Velocity** at a pickup waypoint to slow the approach. [Settings](gui-Settings.md)

A waypoint with no outgoing branches is an **End**. Its **End Distance Tol. (m)** sets how close the robot must get to finish the path. For a pose waypoint, **End Angle Tol. (deg)** also lets you set the allowed heading error. To hand off from an intermediate waypoint, edit its outgoing branch. [Editing paths](gui-Editing-Paths.md)
