# Navigation grid editor

Open **Navigation Grid** from the main menu to edit the obstacle map used by the robot's pathfinder. The grid is centered on the field image. Each red cell marks a location the robot's center must avoid. Leave enough clearance around walls and obstacles for the bumpers to pass.

## Mark obstacles

1. Click a cell to toggle it between blocked and clear.
2. To paint a larger obstacle, start dragging on a clear cell. To erase part of an obstacle, start dragging on a blocked cell.
3. Release the pointer to save the stroke. The GUI saves edits to `navgrid.json` in your project's `pathplanner/` deploy directory. Deploy that file with the robot project to use the edited grid. See [Pathfinding](pplib-Pathfinding.md).

## Set the grid size

Choose **Edit Grid** to enter **Node Size**, **Field Length** and **Field Width**, all in meters. Smaller cells let you represent narrower gaps. Larger cells give the pathfinder fewer cells to search.

**Confirm** replaces the entire grid with a blank grid of the specified size, clearing all painted obstacles. **Restore Default** replaces it with the bundled field grid and its obstacles.
