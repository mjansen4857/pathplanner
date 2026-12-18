# Editing paths

A path is a graph of waypoints. The robot drives toward one waypoint at a time. Each outgoing branch specifies when the robot should switch to the next waypoint. A path can fork into alternate routes and those routes can meet again.

<img src="../images/path_editor.png" alt="Pickup path on the field beside its waypoint graph and Halfway event" border-effect="rounded" thumbnail="true"/>

## Lay out a path

1. In the project browser, choose **Add new path** in the paths pane. Click the new card's field preview (or **Edit** in compact view). A new path has two pose waypoints connected by a distance branch.
2. Drag the green start marker and red end marker to their positions on the field. Click a waypoint to center its graph card and open its settings, where you can enter exact coordinates and a heading. [Editing waypoints](gui-Editing-Waypoints.md)
3. Double-click the field to add a pose waypoint. When the path has a single end, the editor connects that end to the new waypoint. When it has several ends, the editor leaves the new waypoint disconnected so you can choose its predecessor.
4. To create a fork, drag from the bottom connector of a waypoint that already has an outgoing branch to empty space on the graph. Choose the new waypoint type and the transition, then select **Save**. To join an existing route, drop on the top connector of its next waypoint.

**Add Waypoint** in the graph toolbar creates a disconnected waypoint of the selected type. Drag its field marker or edit its coordinates, then connect it to the graph. Moving a graph card by its header only changes the diagram layout.

## Set the handoff

Click a branch or its transition label to edit or delete it. The transition belongs to the waypoint you are **leaving**. For example, if you set a 0.25 m distance on a branch from a pickup waypoint to a scoring waypoint, the robot begins targeting the scoring waypoint as it approaches the pickup.

| Transition | When the robot takes the branch |
| --- | --- |
| **Distance** | The robot is within the specified radius of the active waypoint, or its projected progress along the incoming segment has passed the corresponding threshold. Increase the distance to turn toward the next waypoint earlier. |
| **Condition** | The named condition in robot code is true. Set **Preview Distance (m)** to model this handoff in the GUI. [Events and conditions](gui-Events-and-Conditions.md) |

If several branches are eligible on the same update, the robot takes the first one in the order you added them. A runnable graph has one start and every waypoint is reachable from it. To revisit a field position, add a second waypoint at the same coordinates. The editor rejects connections that would lead back to a waypoint already visited on that route.

## Preview the route

The field preview starts the simulated robot at rest at the first waypoint and shows every route to an end. Use the playback bar to pause, restart, or scrub the motion. Each route’s trace and robot share a color with its time flag on the end card. When routes meet at the same end, the card shows a flag for each route, even if their times match.

Hover over a card to see the waypoints and branches that can lead to it. If playback is unavailable after adding a waypoint, check the warning at the top of the graph and connect any extra start nodes. To run the finished path independently, see [Following a single path](pplib-Follow-a-Single-Path.md).

## Export the simulation

Click **Export Image** next to **Move to Other Side** in the graph toolbar. The preview shows the full field and every simulated route, even if you zoomed in or paused playback.

- **Still image** saves a PNG at the field image’s original resolution. Each route keeps its preview color. The robot appears in green at the start and red at the end, including all four modules and configured shapes.
- **Animation** saves a looping WebP at 30 frames per second. The image is 720 pixels tall and keeps the field’s proportions. Shorter routes hold their final pose until all routes restart together.

Select **Save** to choose the file name and location.
