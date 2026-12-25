package com.pathplanner.lib.pathfinding;

import java.io.File;

/**
 * @deprecated Use {@link GridPathfinder}. This compatibility class uses the same synchronous
 *     search.
 */
@Deprecated
public class LocalADStar extends GridPathfinder {
  public LocalADStar() {}

  public LocalADStar(File navGridFile) {
    super(navGridFile);
  }

  /**
   * Represents a node in the pathfinding grid
   *
   * @param x X index in the grid
   * @param y Y index in the grid
   */
  public record GridPosition(int x, int y) implements Comparable<GridPosition> {

    @Override
    public int compareTo(GridPosition o) {
      if (x == o.x) {
        return Integer.compare(y, o.y);
      } else {
        return Integer.compare(x, o.x);
      }
    }
  }
}
