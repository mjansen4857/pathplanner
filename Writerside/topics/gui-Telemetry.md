# Telemetry

Open **Telemetry** from the navigation menu to see what the path follower is targeting while your robot code runs.

## Connect to a robot or simulator

- For a robot, set the **roboRIO IP** in **Settings → App Settings**, connect the computer to the robot network, and select **Robot** on the telemetry page.
- For simulation, run the robot project in WPILib simulation on the same computer and select **Simulator**. The GUI connects to `127.0.0.1`.

While connecting, the page displays the server address it is trying to reach. Once connected, run a path or auto to populate the view. The robot library's competition mode disables these NetworkTables updates. See [Robot telemetry](pplib-Telemetry.md).

## Read the field and graphs

The field shows the **active path segment** and two robot outlines. The outline in the theme color shows the measured pose. The gray outline shows the follower's current target pose. As the follower selects a new branch, the segment and target move to the next waypoint.

| Graph | What it shows |
| --- | --- |
| Robot Velocity | Measured and commanded translation speed in meters per second. |
| Angular Velocity | Measured and commanded angular velocity in radians per second. |
| Path Following Error | **XY Error** is the distance in meters from the measured pose to the target. **Theta Error** is the absolute heading difference in radians. |

A jump in XY error when the follower selects a distant waypoint reflects the distance to the new target. Use the field overlay to tell when the target changed.
