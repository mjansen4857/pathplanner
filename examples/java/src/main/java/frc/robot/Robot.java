package frc.robot;

import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.framework.TimedRobot;

public final class Robot extends TimedRobot {
  private final RobotContainer container = new RobotContainer();
  private Command autonomous;

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  @Override
  public void autonomousStart() {
    autonomous = container.getAutonomousCommand();
    if (autonomous != null) {
      CommandScheduler.getInstance().schedule(autonomous);
    }
  }

  @Override
  public void autonomousEnd() {
    if (autonomous != null) {
      autonomous.cancel();
    }
  }

  @Override
  public void teleopStart() {
    CommandScheduler.getInstance().schedule(container.getTeleopPathCommand());
  }

  @Override
  public void teleopEnd() {
    container.getTeleopPathCommand().cancel();
  }
}
