package frc.robot;

import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.config.SwerveDriveConfig;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import java.io.IOException;
import java.util.Arrays;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArraySubscriber;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;

/** Example drivetrain. On hardware, replace the state estimates and apply outputs to the modules. */
public final class SimulatedSwerve {
  // PathPlanner uses field-center coordinates. Field2d draws from the lower-left corner.
  private static final Translation2d FIELD_CENTER = new Translation2d(
      Fields.FRC_2024_CRESCENDO.length / 2, Fields.FRC_2024_CRESCENDO.width / 2);
  private final Field2d field = new Field2d();
  private final StructArraySubscriber<Pose2d> activePath = NetworkTableInstance.getDefault()
      .getStructArrayTopic("/PathPlanner/activePath", Pose2d.struct).subscribe(new Pose2d[0]);

  private Pose2d pose = Pose2d.ZERO;
  private ChassisVelocities speeds = new ChassisVelocities();
  private SwerveModuleVelocity[] modules = {
    new SwerveModuleVelocity(), new SwerveModuleVelocity(),
    new SwerveModuleVelocity(), new SwerveModuleVelocity()
  };

  public SwerveDriveConfig configure() {
    try {
      var config = RobotConfig.fromGUISettings();
      return new SwerveDriveConfig(config, 10 * 2 * Math.PI, () -> pose, next -> pose = next,
          () -> speeds, () -> modules, this::setSetpoint,
          () -> MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED);
    } catch (IOException e) {
      throw new IllegalStateException("Cannot read deploy/pathplanner/settings.json", e);
    }
  }

  private void setSetpoint(SwerveSetpoint setpoint) {
    speeds = setpoint.robotRelativeSpeeds();
    modules = setpoint.moduleStates();
  }

  private static Pose2d fieldPose(Pose2d pose) {
    return new Pose2d(pose.getTranslation().plus(FIELD_CENTER), pose.getRotation());
  }

  public void updateField() {
    field.setRobotPose(fieldPose(pose));
    field.getObject("Path").setPoses(
        Arrays.stream(activePath.get()).map(SimulatedSwerve::fieldPose).toList());
    Telemetry.log("Field", field);
  }

  public void simulate(double loopPeriodSeconds) {
    var translation = new Translation2d(speeds.vx * loopPeriodSeconds, speeds.vy * loopPeriodSeconds);
    pose = new Pose2d(pose.getTranslation().plus(translation.rotateBy(pose.getRotation())),
        pose.getRotation().plus(Rotation2d.fromRadians(speeds.omega * loopPeriodSeconds)));
  }
}
