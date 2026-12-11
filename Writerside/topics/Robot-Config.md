# Robot configuration

Open **Settings → Robot Config** in your robot project. The path preview and the robot's swerve setpoint generator both use this model to calculate how fast the robot can drive, turn, and accelerate. In a Java or C++ robot project, the GUI saves the model in `src/main/deploy/pathplanner/settings.json`.

<img src="../images/robot_config_settings.png" alt="Robot Config showing chassis measurements and calculated drive limits" border-effect="rounded" thumbnail="true"/>

## Chassis and module locations

| Setting | What to enter |
| --- | --- |
| Robot Mass | The mass in kilograms with the battery, bumpers, and mechanisms installed. |
| Robot MOI | The moment of inertia about the robot's vertical axis in kg·m². Use the value from your CAD model or measurements. For a rough estimate with mass distributed uniformly across a rectangle, use mass × (length² + width²) / 12 with dimensions in meters. |
| Module Offsets | The X and Y locations of the four wheel modules relative to the robot center, in meters. Positive X points forward and positive Y points left. Use the same locations as your robot's swerve kinematics. |

The module order in the library is **front left, front right, back left, back right**. For example, the front-right module of a centered rectangular drivetrain has positive X and negative Y.

## Drive modules

| Setting | What to enter |
| --- | --- |
| Wheel Radius | The effective drive wheel radius in meters. |
| Drive Gearing | Motor rotations per wheel rotation. A 6:1 reduction takes a value of 6. |
| Drive Motor | The motor model used on each drive wheel. Select the FOC variant if that matches the controller configuration. |
| Drive Current Limit | The per-motor drive current limit in amps. The model uses this to limit the torque available for acceleration. |
| Friction Torque Current | The motor current, in amps, needed to overcome friction in the drive mechanism. The model subtracts the corresponding torque from the available drive torque. |
| Wheel COF | The coefficient of friction between the wheel tread and the field surface. This determines how much drive force the wheel can transmit before slipping. |

Check **Max Linear Velocity** against the speed your robot reaches on a charged battery. The GUI derives this estimate at 12 V from wheel radius, gearing, motor model, and friction torque current. It also shows estimated linear and angular acceleration and the current limit at which the wheels reach the traction limit.

## Robot outline

Set **Bumper Width** and **Bumper Length** to the outside dimensions in meters. Use **Bumper Offset X** and **Bumper Offset Y** when the center of the bumper outline is offset from the robot center. Under **Robot Features**, add a rectangle, circle, or line to show a mechanism such as an intake. These settings control the robot drawing on the field.

Deploy the project after changing the model. Load the same settings in robot code when you [configure the swerve drive](pplib-Configure-a-Swerve-Drive.md). Set default waypoint speed limits in [App Settings](gui-Settings.md).
