# Register branch conditions

A **Condition** transition lets the robot select a path or auto branch from live state, such as a sensor detecting a game piece. Before building the path command or auto, register a Boolean supplier on the builder's bindings under the exact condition name used by the branch.

Here `beamBreak` is the intake’s existing active-low WPILib `DigitalInput`. In the C++ example it is a member of the subsystem that owns the sensor and outlives the command.

<tabs>
<tab title="Java Commands V2">

```java
var bindings = new AutoBindings();
bindings.registerCondition("Has piece", () -> !beamBreak.get());
```

</tab>
<tab title="C++ Commands V2">

```c++
pathplanner::AutoBindings bindings;
bindings.registerCondition("Has piece", [this] { return !beamBreak.Get(); });
```

</tab>
<tab title="Java Commands V3">

```java
var bindings = new AutoBindings();
bindings.registerCondition("Has piece", () -> !beamBreak.get());
```

</tab>
</tabs>

The follower reads the supplier while evaluating the active node's outgoing branches. In a path, a true condition changes the target waypoint. In an auto, it can interrupt the active path or external command and start the next node.

When the graph has a fallback route, put the condition branch before the fallback in branch order if the condition should win when both are eligible. For example, place **Has piece** before a **Finished** branch to select the scoring route when the intake has a piece on the tick its command completes.

Pass these bindings to the builder during [drivetrain setup](pplib-Configure-a-Swerve-Drive.md#create-the-command-builder).
