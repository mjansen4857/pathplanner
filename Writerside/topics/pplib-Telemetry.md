# Robot telemetry

Path-following commands publish to the default NetworkTables instance during drive updates. Subscribe to these topics in your dashboard or logger.

| Topic | Type | Contents |
| --- | --- | --- |
| `/PathPlanner/currentPose` | `Pose2d` struct | Measured field-centered robot pose. |
| `/PathPlanner/targetPose` | `Pose2d` struct | Current target waypoint position and commanded heading. |
| `/PathPlanner/activePath` | `Pose2d` struct array | Start and target of the segment being followed. The array clears when motion stops. |
| `/PathPlanner/vel` | Double array | Measured linear speed and commanded linear speed (m/s), followed by measured and commanded angular velocity (rad/s). |

## Draw the segment on Field2d

Keep one Field2d and one subscriber for the lifetime of the dashboard. The example draws the active segment on a Crescendo field image.

```java
var field = new Field2d();
var activePath = NetworkTableInstance.getDefault()
    .getStructArrayTopic("/PathPlanner/activePath", Pose2d.struct).subscribe(new Pose2d[0]);
var center = new Translation2d(
    Fields.FRC_2024_CRESCENDO.length / 2, Fields.FRC_2024_CRESCENDO.width / 2);

// Each robot update:
field.getObject("Path").setPoses(Arrays.stream(activePath.get())
    .map(pose -> new Pose2d(pose.getTranslation().plus(center), pose.getRotation())).toList());
Telemetry.log("Field", field);
```

For a Field2d image with its origin at the lower-left corner, add half the field length to each pose's X coordinate and half the width to its Y coordinate. Keep the rotation. Apply the same conversion to the robot pose and the segment before drawing them. Continue to supply field-centered odometry to PathPlannerLib.

## Disable telemetry

Call `PPLibTelemetry.enableCompetitionMode()` in Java or `pathplanner::PPLibTelemetry::enableCompetitionMode()` in C++ during startup to disable these publications for the run.
