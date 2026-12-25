# Project browser

Paths are on the left and autos are on the right. Drag the divider to give either pane more room. Each pane has its own search, sort order and view options. Search matches names in the current folder. Sort by **Recent** to bring the most recently modified items to the top.

<img src="../images/project_page.png" alt="Project browser with Pickup and Score paths beside Example Auto" border-effect="rounded" thumbnail="true"/>

## Open and manage files

- Click **Add new path** or **Add new auto** (+) to create a file in the current folder.
- Click the field preview on a card to open its editor. In **Compact** view, click **Edit**. Use the back arrow to return to the browser.
- Click the name on a card, type a new name and press Enter. Renaming a path here updates the autos that reference it. Update any filenames used directly in robot code as well.
- Open the card menu to **Duplicate** or **Delete** the file. Deleting a path clears its selection in every auto that used it. Open the affected autos to select a replacement path or remove the node.
- Hover over the warning icon on a card to read its graph diagnostics.

## Organize files into folders

Click **Add new folder** at the top level of either pane. Click the folder's name to rename it, or its icon to open it. Drag a card onto a folder to move the item there. Inside a folder, click **Root Folder** to return to the top level, or drag a card onto **Root Folder** to move it out.

Folders organize the browser one level deep. Paths and autos keep their filenames in the deploy directory, so moving a card between folders does not change the name you use in robot code. **Delete path folder** and **Delete auto folder** also delete every file in the selected folder.

## Manage events and conditions

Use **Manage Events** or **Manage Conditions** in the lower right to rename or remove events and conditions across the project. See [Events and conditions](gui-Events-and-Conditions.md).
