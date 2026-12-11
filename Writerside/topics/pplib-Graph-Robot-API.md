# Running a graph on the robot

A path describes where a swerve robot should drive. An auto determines which path or external command should run next. A standalone path starts at the robot's measured pose and targets its root waypoint. An auto also starts from live odometry by default. Pass `true` to the auto builder's reset option to apply the initialized starting pose saved in the GUI.

## Bind an autonomous routine

Construct a Core `SwerveDriveConfig` with your robot configuration, maximum module steering speed, pose and velocity suppliers, measured module states, setpoint consumer, odometry reset callback, and alliance-flip supplier. The control loop defaults to 20 ms. For a different scheduler cadence, pass its period in seconds as the last Java constructor argument or set the C++ `loopPeriod` field (for example, `10_ms`). The setpoint contains robot-relative chassis velocities, four module states, and drive feedforwards. The examples below assume the drivetrain exposes this configured drive.

<tabs>
<tab title="Java Commands V2">

```java
var bindings = new NamedCommands();
bindings.registerCommand("Collect", intake::collectCommand, intake);
bindings.registerCondition("Has piece", intake::hasPiece);
bindings.event("Halfway").onTrue(Commands.print("Halfway to pickup"));

var autos = new AutoBuilder(drive, bindings, drivetrain);
var auto = autos.buildAuto("Example Auto", true);
```

Declare the subsystems used by an external command alongside its factory. The builder uses these declarations to reserve the auto’s requirements. The constructor, `buildAuto`, `followPath`, and `buildAutoChooser` are available in the Java V2 example project. Java file loading reports an `IOException` when a deploy file is missing or malformed.

</tab>
<tab title="C++ Commands V2">

```c++
pathplanner::NamedCommands bindings;
bindings.registerCommand("Collect", [&intake] { return intake.CollectCommand(); }, {&intake});
bindings.registerCondition("Has piece", [&intake] { return intake.HasPiece(); });
bindings.event("Halfway").OnTrue(wpi::cmd::Print("Halfway to pickup"));

pathplanner::AutoBuilder autos{drive, bindings, {&drivetrain}};
auto autonomous = autos.buildAuto("Example Auto", true);
```

Keep the captured subsystems alive while the commands can run. To follow a single deployed path, call `autos.followPath(pathplanner::PathPlannerPath::fromPathFile("Pickup"))`.

</tab>
<tab title="Java Commands V3">

```java
var bindings = new AutoBindings();
bindings.registerCommand(intake.collectCommand());
bindings.registerCondition("Has piece", intake::hasPiece);
bindings.event("Halfway").onTrue(
    Command.noRequirements(co -> System.out.println("Halfway to pickup")));

var paths = new PathPlannerCommands(drivetrainMechanism, drive, bindings);
var auto = paths.auto("Example Auto", true);
```

The command returned by `intake.collectCommand()` is named `Collect`. V3 uses that name to match the external node in the GUI and schedules the same command on each activation. Use `registerCommand("Collect", intake::collectCommand)` when each activation needs a fresh instance.

`AutoBindings` uses WPILib's default scheduler, or accepts the scheduler your robot runs. Use the same scheduler for the returned command. Each active command owns its mechanism requirements. V3 examples use the `com.pathplanner.lib.commandsv3` package.

</tab>
</tabs>

Each bindings instance owns its external command bindings, named event triggers, and live conditions. Use separate instances when two autos should give the same name different meanings. An external node runs its registered command. A named event pulses a trigger. Bind the trigger explicitly to run a command for that event.

## Path execution

- A pose waypoint sets a fixed heading. A translation waypoint holds the heading measured when it becomes the target. A point-towards waypoint computes the bearing from the current robot position to its saved target and adds its angular offset. The unprofiled option applies direct rotation feedback.
- A path checks its active waypoint's outgoing branches in file order and takes the first eligible one. A distance handoff can trigger inside its radius or after crossing the corresponding progress threshold on the incoming segment. A condition handoff reads its registered Boolean supplier. The preview distance is used by the GUI.
- The root and every subsequent waypoint emit their events when they become the target. Fractional branch events fire once each on the selected branch, when the remaining distance to its target divided by the branch length falls to `1 - position` or below. Coincident endpoints produce no fractional events. An early handoff can skip markers farther along the branch.
- Finishing a path requires the active leaf's position and heading tolerances. A branching auto takes the first eligible outgoing edge in file order. A condition can interrupt a running path or external command. After a child finishes, an auto with only condition branches waits for one to become true. Auto branch events fire on traversal, followed by the new node's events.

## Core and pathfinding

Use `PathPlannerPath.startAt(...)` to build a path in robot code. Each `withWaypoint` appends a segment. Its optional distance applies when **leaving the waypoint on that line**. The default handoff is 0.25 m. The last waypoint uses its end tolerance.

```java
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.Node;

// Inside your robot's command factory
var path = PathPlannerPath.startAt(Node.translation(-6, 0))
    .withWaypoint(Node.translation(-2, 0))
    .withWaypoint(Node.translation(-4, 3), 0.6)
    .withWaypoint(Node.pose(-6, 0, Rotation2d.ZERO))
    .build();
return autos.followPath(path);
```

For a fork, keep the fork waypoint in a variable and add a `withBranch(Branch.from(fork).to(...))` chain for each route. On that chain, `withCondition` or `withHandoffDistance` sets the transition into the most recently appended waypoint, and `withEventAt(0.5, "Halfway")` pulses an event halfway along that segment. Add more waypoints inside the chain to extend that route. Reuse a destination node to merge routes, or create a fresh node at the same coordinates to return to a location later in the path. In C++, the corresponding types are `pathplanner::PathNode` and `pathplanner::PathBranch`, and `PathPlannerPath::startAt(...).build()` returns a path pointer accepted by `followPath`.

In Java, load a deployed path with `PathPlannerPath.fromPathFile("Pickup")` or build a linear graph with `PathPlannerPath.fromWaypoints(...)`. For a custom control loop, construct `PathFollower` with the path, robot pose and velocities, condition lookup, and event callback. Once per configured loop period, call `calculate` with fresh measurements and pass the result through the swerve setpoint generator. The command adapters do this for you.

In C++, use `pathplanner::PathPlannerPath::fromPathFile` or build a path with `fromWaypoints` or `fromPositions`, then construct `pathplanner::PathFollower` with the same inputs. Both languages also expose graph constructors for splits, merges, and parallel edges. An executable path has one root and only forward traversal through an acyclic graph. An empty auto finishes immediately.

Both command adapters expose `pathfindToPose` and `pathfindThenFollowPath`. Local AD* reads the deployed navigation grid and emits a path in the same field-centered coordinate system as the graph editor. Set your wheel radius, gearing, motor model, and friction torque current in the GUI so the setpoint generator can derive the available wheel speed and torque.

See the [Java V2 project](https://github.com/mjansen4857/pathplanner/tree/main/examples/java), [C++ V2 project](https://github.com/mjansen4857/pathplanner/tree/main/examples/cpp), and [Java V3 project](https://github.com/mjansen4857/pathplanner/tree/main/examples/java-v3) for drivetrain wiring and scheduler integration.
