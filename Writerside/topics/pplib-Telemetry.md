# Robot telemetry

Path-following commands publish to the default NetworkTables instance during drive updates. Subscribe to these topics in your dashboard or logger.

| Topic | Type | Contents |
| --- | --- | --- |
| `/PathPlanner/currentPose` | `Pose2d` struct | Measured field-centered robot pose. |
| `/PathPlanner/targetPose` | `Pose2d` struct | Current target waypoint position and commanded heading. |
| `/PathPlanner/activePath` | `Pose2d` struct array | Start and target of the segment being followed. The array clears when motion stops. |
| `/PathPlanner/vel` | Double array | Measured linear speed and commanded linear speed (m/s), followed by measured and commanded angular velocity (rad/s). |

## Draw the segment on Field2d

WPILib 2027 Field2d and PathPlannerLib both use the field center as the origin. Pass the measured robot pose and active segment directly to Field2d. Keep one Field2d and one subscriber for the lifetime of the dashboard.

```java
var field = new Field2d();
var activePath = NetworkTableInstance.getDefault()
    .getStructArrayTopic("/PathPlanner/activePath", Pose2d.struct).subscribe(new Pose2d[0]);

// On each update, use the same field-centered pose you give PathPlannerLib.
field.setRobotPose(currentPose);
field.getObject("Path").setPoses(activePath.get());
Telemetry.log("Field", field);
```

## Disable telemetry

Call `PPLibTelemetry.enableCompetitionMode()` in Java or `pathplanner::PPLibTelemetry::enableCompetitionMode()` in C++ during startup to disable these publications for the run.
