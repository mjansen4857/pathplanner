# Events and conditions

Use an **event** to notify robot code that the graph has reached a particular step. Use a **condition** when robot code should decide which branch to take. For example, a pickup path might emit `Start intake` on the way to a game piece and take a `Has piece` branch when the intake sensor trips.

## Assign an event

On a waypoint or auto node card, click the **+** in the **Events** row. On a branch, hover near its transition label to reveal the **+**. Search for an existing name, or type a name and choose **Create**. The **×** on an event removes that assignment.

| Place the event on | When it fires |
| --- | --- |
| Path waypoint | True while the robot targets this waypoint, including the start waypoint. It clears when targeting ends. |
| Path branch | Once the robot reaches the assigned percentage on that branch. Click the percentage and drag the slider to change it. New assignments start at 50%. |
| Auto node | When the auto enters the node, before it starts the path or external command. |
| Auto branch | When the auto takes the branch, before events on the destination node. |

For a path branch, the percentage uses the distance remaining to its destination. On a 4 m branch, a 75% event fires when the robot comes within 1 m of the destination while that branch is active. An early handoff can skip an event, and coincident waypoints give the branch no length. The preview draws a diamond where an event fired. Hover over a warning on the event chip to see which simulated routes missed it.

Bind the event name in robot code to run a command when it fires. [Event triggers](pplib-Triggers.md)

## Assign a condition

Click the branch's transition label, choose **Condition**, enter or select a name, and save it. Register a Boolean supplier under the same name in robot code. The path editor uses the branch's preview distance to simulate when the condition fires. The robot reads the supplier each time it evaluates that branch. [Branch conditions](pplib-Branch-Conditions.md)

## Manage project names

Use **Manage Events** or **Manage Conditions** in the project browser to rename an event or condition across the project's paths and autos. Removing an event deletes its assignments. Removing a condition clears the name on each affected branch, so select another condition or change the transition. If you rename an event or condition, update the matching name in robot code.
