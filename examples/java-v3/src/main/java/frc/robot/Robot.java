package frc.robot;

import com.pathplanner.lib.commandsv3.AutoBindings;
import com.pathplanner.lib.commandsv3.PathPlannerCommands;
import com.pathplanner.lib.config.SwerveDriveConfig;
import java.io.IOException;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.framework.TimedRobot;

public final class Robot extends TimedRobot {
  private final SimulatedSwerve simulation = new SimulatedSwerve();
  private final SwerveDriveConfig drive = simulation.configure();
  private final Command autonomous;

  public Robot() {
    var bindings = new AutoBindings();
    bindings.registerCommand(Command.noRequirements(
        co -> System.out.println("Collected game piece")).named("Collect"));
    bindings.event("Halfway").onTrue(Command.noRequirements(
        co -> System.out.println("Halfway to pickup")).named("Pickup progress"));
    var paths = new PathPlannerCommands(new Mechanism() {}, drive, bindings);
    try {
      autonomous = paths.auto("Example Auto", true);
    } catch (IOException e) {
      throw new IllegalStateException("Cannot load deployed auto", e);
    }
  }

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
    simulation.updateField();
  }

  @Override
  public void autonomousInit() {
    Scheduler.getDefault().schedule(autonomous);
  }

  @Override
  public void simulationPeriodic() {
    simulation.simulate(drive.loopPeriodSeconds);
  }
}
