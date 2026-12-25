# Bind event triggers

A named event exposes a Boolean trigger. A path waypoint holds its trigger true while the follower targets it. Path branch markers and auto events produce a pulse. During robot setup, create a bindings object, register your event handlers on it, and pass it to your [command builder](pplib-Configure-a-Swerve-Drive.md). The `Pickup` example path emits `Halfway` at the midpoint of a branch.

The message command needs no drivetrain requirement, so it can run during the path.

<tabs>
<tab title="Java Commands V2">

```java
var bindings = new AutoBindings();
bindings.event("Halfway").onTrue(Commands.print("Halfway to pickup"));
```

</tab>
<tab title="C++ Commands V2">

```c++
pathplanner::AutoBindings bindings;
bindings.event("Halfway").OnTrue(wpi::cmd::Print("Halfway to pickup"));
```

</tab>
<tab title="Java Commands V3">

```java
var bindings = new AutoBindings();
bindings.event("Halfway").onTrue(Command.noRequirements(
    co -> System.out.println("Halfway to pickup")).named("Pickup progress"));
```

</tab>
</tabs>

## When an event fires

| Event location | Trigger behavior |
| --- | --- |
| Path waypoint | True from target selection (including the root at startup) until the target changes or the path finishes or is interrupted. |
| Path branch | Once when the robot reaches the assigned fraction of that selected segment, measured by remaining straight-line distance to its destination. A marker at 0.5 fires when at most half the segment length remains. |
| Auto node | When the auto enters the node. |
| Auto branch | When the auto takes the branch, before the destination node's events. |

Use `onTrue` (C++ `OnTrue`) to start a command when a waypoint becomes the target. Use `whileTrue` (C++ `WhileTrue`) to cancel a still-running command when targeting ends. If consecutive waypoints share the same event name, its trigger stays true across the handoff.

A path can hand off to the next waypoint before reaching a late branch marker. A zero-length branch has no fractional event positions. For an action that must run whenever a waypoint becomes the target, assign the event to the waypoint.

A trigger schedules its command under normal WPILib requirement rules. A command that needs a subsystem already held by the auto or path can interrupt the routine. To make the auto wait for a command to finish, add an [external command node](pplib-Named-Commands.md) and a **Finished** branch.
