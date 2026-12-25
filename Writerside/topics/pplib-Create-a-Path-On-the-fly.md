# Create a path in robot code

Use `PathPlannerPath.startAt` in Java or `PathPlannerPath::startAt` in C++ to choose a root waypoint in field-center coordinates. The Java examples use the nested `PathPlannerPath.PathNode` and `PathPlannerPath.PathBranch` types. C++ types are in the `pathplanner` namespace. Append waypoints in travel order and call `build()` to get a path. Pass the path to the command builder from [Follow a single path](pplib-Follow-a-Single-Path.md).

## Build a waypoint chain

This route starts at a translation waypoint, drives through a second translation waypoint, then finishes at a pose facing zero degrees. The 0.6 m handoff on the middle waypoint lets the robot turn toward the finish as it approaches that waypoint.

<tabs>
<tab title="Java">

```java
var middle = PathNode.translation(-4, 0)
    .withConstraints(new PathConstraints(2.0, Math.PI, 2 * Math.PI));
var path = PathPlannerPath.startAt(PathNode.translation(-6, 0))
    .withWaypoint(middle, 0.6)
    .withWaypoint(PathNode.pose(-2, 1, Rotation2d.ZERO))
    .build();
var command = builder.followPath(path);
```

</tab>
<tab title="C++">

```c++
auto middle = PathNode::translation(-4_m, 0_m)
    .withConstraints(PathConstraints{2_mps, 180_deg_per_s, 360_deg_per_s_sq});
auto path = PathPlannerPath::startAt(PathNode::translation(-6_m, 0_m))
    .withWaypoint(middle, 0.6_m)
    .withWaypoint(PathNode::pose(-2_m, 1_m, {}))
    .build();
auto command = builder.followPath(path);
```

</tab>
</tabs>

The optional distance on `withWaypoint` applies when **leaving the appended waypoint**. The default handoff is 0.25 m. Each final waypoint (a leaf) has its own ending tolerance.

To aim at a location while driving, use `PathNode.pointTowards(x, y, target)` in Java or `PathNode::pointTowards(x, y, target)` in C++. The target is a field position. An optional rotation offset lets a mechanism on the side or rear of the robot face it.

## Set waypoint limits

Use `node.withConstraints(limits)` to set the maximum linear speed, angular speed and angular acceleration for one waypoint. Use `node.withMaxVelocity(speed)` to change only its linear speed limit. Both methods return a new node. Pass that node to `withWaypoint`.

The example above limits the approach to the middle waypoint to 2 m/s, 180°/s and 360°/s². When the target changes, the follower switches to the next waypoint's limits. The defaults for nodes created in code are 3 m/s, 540°/s and 720°/s².

Read a waypoint's stored `PathConstraints` with `waypoint.constraints()` in Java or `waypoint.constraints` in C++.

## Set ending tolerances

A path finishes when the robot is within both the position and heading tolerances of the active leaf. The defaults are **10 cm and 2°**. To set a different tolerance on one leaf, call `withEndTolerance` on the node before adding it to the path.

<tabs>
<tab title="Java">

```java
var finish = PathNode.pose(-2, 1, Rotation2d.ZERO)
    .withEndTolerance(0.01, Rotation2d.fromDegrees(2));
```

</tab>
<tab title="C++">

```c++
auto finish = PathNode::pose(-2_m, 1_m, {}).withEndTolerance(0.01_m, 2_deg);
```

</tab>
</tabs>

If you already have a collection of `Waypoint` objects, pass it to `fromWaypoints` to build a linear path. These examples set a 25 cm handoff at intermediate waypoints and a 1 cm position tolerance at the finish. The same `EndTolerance` value also works with [pathfinding](pplib-Pathfinding.md).

<tabs>
<tab title="Java">

```java
var tolerance = new PathPlannerPath.EndTolerance(0.01, Math.toRadians(2));
var linear = PathPlannerPath.fromWaypoints(waypoints, tolerance);
```

To specify both distances, use `PathPlannerPath.fromWaypoints(waypoints, new PathPlannerPath.DistanceTransition(0.4), tolerance)`.

</tab>
<tab title="C++">

```c++
EndTolerance tolerance{0.01_m, 2_deg};
auto linear = PathPlannerPath::fromWaypoints(waypoints, tolerance);
```

To specify both distances, use `PathPlannerPath::fromWaypoints(waypoints, 0.4_m, tolerance)`. The C++ position factory also accepts `PathPlannerPath::fromPositions(positions, endRotation, constraints, tolerance)`.

</tab>
</tabs>

To apply one tolerance to every leaf of an existing path, use `path.withEndTolerance(tolerance)` in Java or `path->withEndTolerance(tolerance)` for a C++ path returned by `build()`. This returns a new path and leaves the original unchanged. The C++ result is a value. Use `std::make_shared<PathPlannerPath>(path->withEndTolerance(tolerance))` to pass it to `followPath`.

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
