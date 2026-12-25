package frc.robot;

import com.pathplanner.lib.commandsv3.AutoBindings;
import com.pathplanner.lib.commandsv3.PathPlannerCommands;
import com.pathplanner.lib.config.SwerveDriveConfig;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.pathfinding.Pathfinding;
import java.io.IOException;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.framework.TimedRobot;
import org.wpilib.tunable.Tunables;

public final class Robot extends TimedRobot {
  private final SimulatedSwerve simulation = new SimulatedSwerve();
  private final SwerveDriveConfig drive = simulation.configure();
  private final Command autonomous;
  private final Command teleopPath;
  private final PathPlannerCommands paths;
  private final BooleanSupplier runPathfinding =
      Tunables.addBoolean("Run pathfinding example", false);
  private Command activeTeleop;

  public Robot() {
    var bindings = new AutoBindings();
    bindings.registerCommand(Command.noRequirements(
        co -> System.out.println("Collected game piece")).named("Collect"));
    bindings.event("Halfway").onTrue(Command.noRequirements(
        co -> System.out.println("Halfway to pickup")).named("Pickup progress"));
    bindings.registerCondition("TakeLeft", Tunables.addBoolean("Take left teleop route", false));
    bindings.event("TeleopMidpoint").onTrue(Command.noRequirements(
        co -> System.out.println("Teleop path midpoint")).named("Teleop progress"));
    paths = new PathPlannerCommands(drive, bindings, new Mechanism() {});
    teleopPath = paths.followPath(TeleopPath.create());
    // Load the grid now and pick a fresh goal at teleop start.
    Pathfinding.ensureInitialized();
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
  public void autonomousStart() {
    Scheduler.getDefault().schedule(autonomous);
  }

  @Override
  public void autonomousEnd() {
    Scheduler.getDefault().cancel(autonomous);
  }

  @Override
  public void teleopStart() {
    if (runPathfinding.getAsBoolean()) {
      var goal = TeleopPath.randomGoal();
      simulation.showPathfindingTarget(goal);
      activeTeleop =
          paths.pathfindToPose(
              goal, new PathConstraints(3, Math.toRadians(540), Math.toRadians(720)));
    } else {
      activeTeleop = teleopPath;
    }
    Scheduler.getDefault().schedule(activeTeleop);
  }

  @Override
  public void teleopEnd() {
    Scheduler.getDefault().cancel(activeTeleop);
  }

  @Override
  public void simulationPeriodic() {
    simulation.simulate(drive.loopPeriodSeconds);
  }
}
