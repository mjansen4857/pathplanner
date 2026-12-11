# Register external commands

Use an **External Command** node in an auto when a robot command should occupy a step of the routine. A **Finished** branch from that node waits for the command to finish. For an action that should start while the robot continues on a path, use an [event trigger](pplib-Triggers.md).

Register the exact name used by the external command node, such as `Collect`, on the builder’s bindings before building the auto. The example command prints `Collect` once. For an intake, register the command that runs the motor and finishes when collection is complete.

In Commands V2 the factory creates a fresh command on each visit. For a command that uses a subsystem, also pass that subsystem as the requirement when registering the factory (a requirements list in C++). The auto reserves those subsystems. In Commands V3 the named command supplies its own requirements. Register a name and factory to create a fresh command on each visit.

<tabs>
<tab title="Java Commands V2">

```java
var bindings = new AutoBindings();
bindings.registerCommand("Collect", () -> Commands.print("Collect"));
```

</tab>
<tab title="C++ Commands V2">

```c++
pathplanner::AutoBindings bindings;
bindings.registerCommand("Collect", [] { return wpi::cmd::Print("Collect"); });
```

</tab>
<tab title="Java Commands V3">

```java
var bindings = new AutoBindings();
bindings.registerCommand(Command.noRequirements(co -> System.out.println("Collect")).named("Collect"));
```

</tab>
</tabs>

Bindings belong to the instance passed to the builder. To give a name a different meaning in another routine, create a separate bindings instance and use it with that routine's builder. Commands V2 offers `withBindings` to create another builder for the same drivetrain.

Pass these bindings to the builder during [drivetrain setup](pplib-Configure-a-Swerve-Drive.md#create-the-command-builder).
