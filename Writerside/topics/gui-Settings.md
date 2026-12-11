# GUI settings

Choose **Settings** from the main navigation menu. The **Robot Config** tab describes your swerve drive and the robot outline drawn on the field. For the measurements and units, see [Robot configuration](Robot-Config.md).

<img src="../images/app_settings.png" alt="App Settings with default waypoint constraints, field image, theme color and roboRIO IP" border-effect="rounded" thumbnail="true"/>

## Default waypoint constraints

In **App Settings**, set the limits for waypoints with **Use Default Constraints** enabled. Changing these values updates the waypoints that use the defaults across the open project. To give one waypoint its own limits, clear **Use Default Constraints** on its card in the path editor. See [Editing waypoints](gui-Editing-Waypoints.md).

| Setting | What it limits |
| --- | --- |
| Max Velocity | Translation speed in meters per second. |
| Max Angular Velocity | Rotation speed in degrees per second. |
| Max Angular Accel | Angular acceleration in degrees per second squared. |

The GUI writes the robot configuration and project defaults to `settings.json` in the project's `pathplanner/` deploy directory.

## Field image and theme

Select a built-in **Field Image** or choose **Import Custom...**. For a custom field, choose a PNG or JPG, give it a unique name and enter **Pixels Per Meter**. Divide a known distance in image pixels by its real length in meters. For example, a 500-pixel marking that spans 2.5 meters gives a scale of 200 pixels per meter. The center of the image corresponds to field coordinates `(0, 0)`, with positive X to the right and positive Y up.

Custom images are stored on the computer where you import them. **Theme Color** changes the app's accent color.

## Telemetry address

Enter the robot's IPv4 address under **PPLib Telemetry → roboRIO IP**. For example, team 3015's address on the team network is `10.30.15.2`. To connect to local simulation, select **Simulator** on the [Telemetry page](gui-Telemetry.md).
