package frc.robot;

import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.config.SwerveDriveConfig;
import com.pathplanner.lib.util.swerve.SwerveSetpoint;
import java.io.IOException;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/** Example drivetrain. On hardware, replace the state estimates and apply outputs to the modules. */
public final class SimulatedSwerve {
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

  public void simulate(double loopPeriodSeconds) {
    var translation = new Translation2d(speeds.vx * loopPeriodSeconds, speeds.vy * loopPeriodSeconds);
    pose = new Pose2d(pose.getTranslation().plus(translation.rotateBy(pose.getRotation())),
        pose.getRotation().plus(Rotation2d.fromRadians(speeds.omega * loopPeriodSeconds)));
  }
}
