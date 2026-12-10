package frc.robot.subsystems;

import com.pathplanner.lib.config.SwerveDriveConfig;
import frc.robot.SimulatedSwerve;
import org.wpilib.command2.SubsystemBase;

/** The Commands V2 requirement for the simulated drivetrain. */
public final class SwerveSubsystem extends SubsystemBase {
  private final SimulatedSwerve simulation = new SimulatedSwerve();
  public final SwerveDriveConfig drive = simulation.configure();

  @Override
  public void periodic() {
    simulation.updateField();
  }

  @Override
  public void simulationPeriodic() {
    simulation.simulate(drive.loopPeriodSeconds);
  }
}
