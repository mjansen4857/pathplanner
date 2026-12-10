package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import frc.robot.subsystems.SwerveSubsystem;
import java.io.IOException;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

public final class RobotContainer {
  private final SwerveSubsystem drivetrain = new SwerveSubsystem();
  private final Selectable<Command> autoChooser;

  public RobotContainer() {
    var bindings = new NamedCommands();
    bindings.registerCommand("Collect", () -> Commands.print("Collected game piece"));
    bindings.event("Halfway").onTrue(Commands.print("Halfway to pickup"));
    var autos = new AutoBuilder(drivetrain.drive, bindings, drivetrain);
    try {
      autoChooser = autos.buildAutoChooser("Example Auto", true);
    } catch (IOException e) {
      throw new IllegalStateException("Cannot load deployed auto", e);
    }
    Tunables.publish("Autonomous", autoChooser);
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}
