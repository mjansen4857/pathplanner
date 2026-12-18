# Editing autos

An auto connects paths and external commands into an autonomous routine. For example, an auto can follow a pickup path, run an intake command, then choose a scoring path when a sensor detects a game piece.

<img src="../images/auto_editor.png" alt="Example auto connecting the Pickup path, Collect command, and Score path" border-effect="rounded" thumbnail="true"/>

## Build a sequence

1. Choose **Add new auto** in the autos pane of the project browser. Click the new card's field preview (or **Edit** in compact view). A new auto starts empty.
2. Select **Add Path** and choose an existing project path. Use the path dropdown on the card to change the selection or **Open Path** to edit that path. You can reference the same path in several nodes or autos.
3. Select **Add Command** and enter the **Command Name** registered in your robot code. An external command occupies this step until it finishes or a condition sends the auto elsewhere. [Registering external commands](pplib-Named-Commands.md)
4. Drag from the bottom connector of the path card to the top connector of the command card. Choose **Finished** and **Save**. The command will start when the path finishes. You can also drag a connector onto empty graph space to create and connect a node in one operation.

The card with no incoming branch is **Start**. A node with no outgoing branch is an **End**. Connect the cards so there is one start and all steps are reachable. Hover over the warning indicator for details about disconnected nodes, missing paths, or unset names.

## Choose between routes

For example, to leave an intake command as soon as the robot collects a piece, connect its bottom connector to the scoring path. Choose **Condition**, enter `Has piece`, and save. Register that name in robot code with the intake sensor as its source. When the sensor turns true, the auto interrupts the command if it is still running and starts the scoring path. [Events and conditions](gui-Events-and-Conditions.md)

Each node can have one **Finished** branch and multiple **Condition** branches. If a path or command finishes and every outgoing branch uses a condition, the auto waits for a condition to become true. When several branches are eligible, the robot takes the first in the order you added them. Click a transition label to change or delete that branch.

## Set the starting pose

Expand **Starting Pose** to enter field-centered X and Y in meters and a heading in degrees. You can also drag the robot's position and rotation handles on the field. If you haven't set a starting pose and the auto starts with a path, the editor copies the position of that path's single start waypoint. A pose waypoint also supplies its heading. Other waypoint types supply a heading of zero. After this initial copy, edit the auto's starting pose directly.

Robot code can request an odometry reset to the saved starting pose when building the auto. With the default reset option, the auto starts from the robot's measured pose. [Building an auto](pplib-Build-an-Auto.md)

## Preview the auto

Click the eye icon in the upper-left corner of a **Start** card. This starts the preview at the auto's starting pose and enables the preview buttons on that card's direct children. Select the next steps you want to see. Turning off a card also clears any selected steps you can no longer reach from the selected Start. The auto file saves your selection and command delays, so opening it again restores the same preview. Hover over a card to highlight the paths that lead to it.

Select both arms of a branch to play both routes together. Match each robot and its trace to the legend in the lower-right corner of the graph to see that route’s total time, including command delays. Branches inside a selected path also appear as separate routes. Each robot continues from the pose and speed it reached in the previous step. Use the playback bar to pause, restart, or scrub through all routes together. Shorter routes hold their final pose until the longest route ends.

A **Finished** branch follows its path to completion. For a **Condition** branch leaving a path, **Preview Distance (m)** controls how close the robot gets to the final waypoint on its approach before switching to the next step. On an **External Command** card, set **Preview Delay (s)** to the time the robot should wait in place before taking either type of branch. The default is zero. This setting affects GUI playback only.

### Preview a Choreo trajectory

Place the `.traj` file in the `choreo` folder inside your project's deploy directory. On the **External Command** card, click **Choreo** and choose the file. The editor draws its line on the field. Turn on the card's eye icon to include the trajectory in playback.

**This is a preview only.** PPLib will not automatically follow the trajectory. Your [registered command](pplib-Named-Commands.md) must handle following it on the robot.

The preview uses the file's positions, headings, and timestamps directly, starting at its first pose. The recorded duration replaces the preview delay. Click the filename to choose another trajectory or **Clear Choreo preview** to restore the saved delay. If the file is missing or invalid, the card shows a warning and playback uses the saved delay.

## Export the simulation

Use the eye icons to select the steps and branches you want to include. Click **Export Image** next to **Move to Other Side** to [save the preview as a PNG or animated WebP](gui-Editing-Paths.md#export-the-simulation). The PNG shows the start and end of each complete route. The animation includes command delays and selected Choreo trajectories.
