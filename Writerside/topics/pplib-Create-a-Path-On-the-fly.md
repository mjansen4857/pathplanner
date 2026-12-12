# Create a path in robot code

Use `PathPlannerPath.startAt` in Java or `PathPlannerPath::startAt` in C++ to choose a root waypoint in field-center coordinates. The Java examples use the nested `PathPlannerPath.PathNode` and `PathPlannerPath.PathBranch` types. C++ types are in the `pathplanner` namespace. Append waypoints in travel order and call `build()` to get a path. Pass the returned object to the builder’s `followPath` method as shown in [Follow a single path](pplib-Follow-a-Single-Path.md).

## Build a waypoint chain

This route starts at a translation waypoint, drives through a second translation waypoint, then finishes at a pose facing zero degrees. The 0.6 m handoff on the middle waypoint lets the robot turn toward the finish as it approaches that waypoint.

<tabs>
<tab title="Java">

```java
var path = PathPlannerPath.startAt(PathNode.translation(-6, 0))
    .withWaypoint(PathNode.translation(-4, 0), 0.6)
    .withWaypoint(PathNode.pose(-2, 1, Rotation2d.ZERO))
    .build();
```

</tab>
<tab title="C++">

```c++
auto path = PathPlannerPath::startAt(PathNode::translation(-6_m, 0_m))
    .withWaypoint(PathNode::translation(-4_m, 0_m), 0.6_m)
    .withWaypoint(PathNode::pose(-2_m, 1_m, {}))
    .build();
```

</tab>
</tabs>

The optional distance on `withWaypoint` applies when **leaving the appended waypoint**. The default handoff is 0.25 m. A leaf finishes using its own position and heading tolerances, which default to 0.1 m and 2 degrees. Use `withEndTolerance` on the leaf to change them.

To aim at a location while driving, use `PathNode.pointTowards(x, y, target)` in Java or `PathNode::pointTowards(x, y, target)` in C++. The target is a field position. An optional rotation offset lets a mechanism on the side or rear of the robot face it. Chain `withMaxVelocity` on a node to limit its approach speed.

If your code already supplies a collection of `Waypoint` objects, `PathPlannerPath.fromWaypoints` (C++ `PathPlannerPath::fromWaypoints`) builds a linear path with a common handoff distance.

## Add a fork and merge

Keep the fork and finish nodes in variables. Attach a route for each alternative with `withBranch`, in priority order. In this example, a live `TakeLeft` condition selects the upper route. If it stays false until the robot reaches the fork's handoff distance, the lower route becomes eligible. Both routes end at the same node.

<tabs>
<tab title="Java">

```java
var fork = PathNode.translation(-4, 0);
var finish = PathNode.pose(-1, 0, Rotation2d.ZERO);
var path = PathPlannerPath.startAt(PathNode.translation(-6, 0))
    .withWaypoint(fork)
    .withBranch(PathBranch.from(fork).to(PathNode.translation(-2, 1))
        .withCondition("TakeLeft")

        .withWaypoint(finish))
    .withBranch(PathBranch.from(fork).to(PathNode.translation(-2, -1))
        .withHandoffDistance(0.3)
        .withWaypoint(finish))
    .build();
```

</tab>
<tab title="C++">

```c++
auto fork = PathNode::translation(-4_m, 0_m);
auto finish = PathNode::pose(-1_m, 0_m, {});
auto path = PathPlannerPath::startAt(PathNode::translation(-6_m, 0_m))
    .withWaypoint(fork)
    .withBranch(PathBranch::from(fork).to(PathNode::translation(-2_m, 1_m))
        .withCondition("TakeLeft")

        .withWaypoint(finish))
    .withBranch(PathBranch::from(fork).to(PathNode::translation(-2_m, -1_m))
        .withHandoffDistance(0.3_m)
        .withWaypoint(finish))
    .build();
```

</tab>
</tabs>

On a branch chain, `withCondition` and `withHandoffDistance` set the transition for the most recently added segment. Register `TakeLeft` before scheduling the path. See [Branch conditions](pplib-Branch-Conditions.md).

To attach an event to a segment, use `withEventAt`. To hold an event true while a waypoint is the target, use `withEventOnTarget` on the node. See [Event triggers](pplib-Triggers.md).

Each executable path has one root and directed branches without cycles. Reuse a node to merge alternative routes. To revisit the same field position later on one route, create a new node at those coordinates.
