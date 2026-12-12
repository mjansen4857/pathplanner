package frc.robot;

import com.pathplanner.lib.auto.AutoBindings;
import com.pathplanner.lib.auto.PathPlannerCommands;
import frc.robot.subsystems.SwerveSubsystem;
import java.io.IOException;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

public final class RobotContainer {
  private final SwerveSubsystem drivetrain = new SwerveSubsystem();
  private final Selectable<Command> autoChooser;
  private final Command teleopPath;

  public RobotContainer() {
    var bindings = new AutoBindings();
    bindings.registerCommand("Collect", () -> Commands.print("Collected game piece"));
    bindings.event("Halfway").onTrue(Commands.print("Halfway to pickup"));
    bindings.registerCondition("TakeLeft", Tunables.addBoolean("Take left teleop route", false));
    bindings.event("TeleopMidpoint").onTrue(Commands.print("Teleop path midpoint"));
    var autos = new PathPlannerCommands(drivetrain.drive, bindings, drivetrain);
    teleopPath = autos.followPath(TeleopPath.create());
    try {
      autoChooser = autos.buildAutoChooser("Example Auto", true);
    } catch (IOException e) {
      throw new IllegalStateException("Cannot load deployed auto", e);
    }
    Tunables.publish("Autonomous", autoChooser);
  }

  public Command getTeleopPathCommand() {
    return teleopPath;
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}
