package com.pathplanner.lib.pathfinding;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.google.gson.JsonPrimitive;
import com.pathplanner.lib.path.GraphJson;
import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.util.Pair;

/** Field-centered occupancy grid and reusable search state for a single planner. */
final class NavGrid {
  private record GridData(int width, int height, double size, boolean[] cells) {}

  private final int width;
  private final int height;
  private final double size;
  private final boolean[] fixed;
  private boolean[] occupied;
  private boolean[] updated;

  // The heap stores cell IDs. A cell's slot is zero until discovered and -1 once closed.
  private final int[] heap;
  private int heapSize;
  private final int[] slot;
  private final int[] parent;
  private final long[] cost;
  private final long[] estimate;

  NavGrid(File file) {
    GridData grid = load(file);
    width = grid.width();
    height = grid.height();
    size = grid.size();
    fixed = grid.cells();
    occupied = fixed.clone();
    updated = new boolean[fixed.length];
    heap = new int[fixed.length + 1];
    slot = new int[fixed.length];
    parent = new int[fixed.length];
    cost = new long[fixed.length];
    estimate = new long[fixed.length];
  }

  private static GridData load(File file) {
    try {
      return GraphJson.read(file.toPath(), NavGrid::parse);
    } catch (IOException e) {
      // Preserve the empty 16.54 m by 8.02 m fallback for absent or malformed files.
      int cols = (int) Math.ceil(16.54 / 0.2);
      int rows = (int) Math.ceil(8.02 / 0.2);
      return new GridData(cols, rows, 0.2, new boolean[cols * rows]);
    }
  }

  private static GridData parse(JsonObject file) {
    double size = GraphJson.number(file, "nodeSizeMeters");
    var field = GraphJson.position(file, "field_size");
    var rows = GraphJson.array(file, "grid");
    if (size <= 0
        || rows.isEmpty()
        || rows.size() != Math.ceil(field.getY() / size)
        || !(rows.get(0) instanceof JsonArray first)
        || first.isEmpty()
        || first.size() != Math.ceil(field.getX() / size)
        || first.size() > (Integer.MAX_VALUE - 1) / rows.size()) {
      throw new IllegalArgumentException("Invalid navgrid dimensions");
    }
    int width = first.size();
    boolean[] cells = new boolean[width * rows.size()];
    for (int y = 0; y < rows.size(); y++) {
      if (!(rows.get(y) instanceof JsonArray row) || row.size() != width) {
        throw new IllegalArgumentException("Invalid navgrid row " + y);
      }
      for (int x = 0; x < width; x++) {
        if (!(row.get(x) instanceof JsonPrimitive value) || !value.isBoolean()) {
          throw new IllegalArgumentException("Invalid navgrid cell");
        }
        cells[y * width + x] = value.getAsBoolean();
      }
    }
    return new GridData(width, rows.size(), size, cells);
  }

  int width() {
    return width;
  }

  int height() {
    return height;
  }

  double cellSize() {
    return size;
  }

  private double gridCoordinate(double meters, int count) {
    double value = meters / size + count * 0.5;
    // Decimal cell sizes can put an exact boundary a few ulps to either side of a grid line.
    double line = Math.rint(value);
    if (Math.abs(value - line) <= 4 * Math.ulp(1.0) * count) value = line;
    // The positive field boundary belongs to the last cell on an unpadded grid.
    return value == count ? Math.nextDown(value) : value;
  }

  private double gridX(Translation2d pos) {
    return gridCoordinate(pos.getX(), width);
  }

  private double gridY(Translation2d pos) {
    return gridCoordinate(pos.getY(), height);
  }

  int cell(Translation2d pos) {
    double x = gridX(pos);
    double y = gridY(pos);
    return x >= 0 && x < width && y >= 0 && y < height ? (int) y * width + (int) x : -1;
  }

  private Translation2d center(int id) {
    return new Translation2d(
        (id % width + 0.5 - width * 0.5) * size, (id / width + 0.5 - height * 0.5) * size);
  }

  boolean blocked(Translation2d pos) {
    int id = cell(pos);
    return id < 0 || occupied[id];
  }

  /** Replace the dynamic layer, reporting changes only to the combined occupancy. */
  boolean setDynamicObstacles(List<Pair<Translation2d, Translation2d>> obstacles) {
    System.arraycopy(fixed, 0, updated, 0, fixed.length);
    for (var obstacle : obstacles) {
      var a = obstacle.getFirst();
      var b = obstacle.getSecond();
      double ax = gridX(a);
      double ay = gridY(a);
      double bx = gridX(b);
      double by = gridY(b);
      if (Double.isNaN(ax) || Double.isNaN(ay) || Double.isNaN(bx) || Double.isNaN(by)) continue;
      int x0 = Math.max(0, (int) Math.floor(Math.min(ax, bx)));
      int x1 = Math.min(width - 1, (int) Math.floor(Math.max(ax, bx)));
      int y0 = Math.max(0, (int) Math.floor(Math.min(ay, by)));
      int y1 = Math.min(height - 1, (int) Math.floor(Math.max(ay, by)));
      if (x0 > x1) continue;
      for (int y = y0; y <= y1; y++) {
        Arrays.fill(updated, y * width + x0, y * width + x1 + 1, true);
      }
    }
    if (Arrays.equals(occupied, updated)) return false;
    var previous = occupied;
    occupied = updated;
    updated = previous;
    return true;
  }

  /**
   * Keep a free endpoint exact. A blocked endpoint chooses the closest center, ties in row order.
   */
  Translation2d nearest(Translation2d pos) {
    int id = cell(pos);
    if (id < 0) return null;
    if (!occupied[id]) return pos;
    double x = gridX(pos);
    double y = gridY(pos);
    double best = Double.POSITIVE_INFINITY;
    // Dividing by a decimal cell size can shift exact ties by a few floating-point units.
    double roundoff = 4 * Math.ulp(1.0) * Math.max(width, height);
    int chosen = -1;
    for (int row = 0; row < height; row++) {
      double dy = row + 0.5 - y;
      if (dy * dy >= best) continue;
      for (int col = 0; col < width; col++) {
        int candidate = row * width + col;
        if (occupied[candidate]) continue;
        double dx = col + 0.5 - x;
        double distance = dx * dx + dy * dy;
        if (distance + roundoff * (Math.abs(dx) + Math.abs(dy)) < best) {
          chosen = candidate;
          best = distance;
        }
      }
    }
    return chosen < 0 ? null : center(chosen);
  }

  boolean clear(Translation2d a, Translation2d b) {
    if (blocked(a) || blocked(b)) return false;
    return clear(gridX(a), gridY(a), gridX(b), gridY(b));
  }

  /** Check both the boundary and the interior of the triangle in cell units. */
  boolean clearTriangle(Translation2d a, Translation2d b, Translation2d c) {
    if (blocked(a) || blocked(b) || blocked(c)) return false;
    double ax = gridX(a), ay = gridY(a);
    double bx = gridX(b), by = gridY(b);
    double cx = gridX(c), cy = gridY(c);
    if (!clear(ax, ay, cx, cy)) return false;
    if ((ax == bx && ay == by) || (bx == cx && by == cy)) return true;
    if (!clear(ax, ay, bx, by) || !clear(bx, by, cx, cy)) return false;

    // The edges catch every partially covered cell. A fully enclosed cell needs at least
    // one square unit of area and its center lies on the inner side of all three edges.
    double twiceArea = cross(ax, ay, bx, by, cx, cy);
    if (Math.abs(twiceArea) < 2) return true;
    int x0 = (int) Math.ceil(Math.min(ax, Math.min(bx, cx)));
    int x1 = (int) Math.max(ax, Math.max(bx, cx));
    int y0 = (int) Math.ceil(Math.min(ay, Math.min(by, cy)));
    int y1 = (int) Math.max(ay, Math.max(by, cy));
    for (int y = y0; y < y1; y++) {
      for (int x = x0; x < x1; x++) {
        if (!occupied[y * width + x]) continue;
        if (twiceArea * cross(ax, ay, bx, by, x + 0.5, y + 0.5) >= 0
            && twiceArea * cross(bx, by, cx, cy, x + 0.5, y + 0.5) >= 0
            && twiceArea * cross(cx, cy, ax, ay, x + 0.5, y + 0.5) >= 0) return false;
      }
    }
    return true;
  }

  private static double cross(double ax, double ay, double bx, double by, double x, double y) {
    return (bx - ax) * (y - ay) - (by - ay) * (x - ax);
  }

  /** Traverse grid lines in crossing order, using the actual endpoints in cell units. */
  private boolean clear(double x0, double y0, double x1, double y1) {
    int x = (int) x0;
    int y = (int) y0;
    int endX = (int) x1;
    int endY = (int) y1;
    int sx = Integer.compare(endX, x);
    int sy = Integer.compare(endY, y);
    double dx = Math.abs(x1 - x0);
    double dy = Math.abs(y1 - y0);
    double epsilon = 1e-12 * (dx + dy);
    boolean alongXEdge = dx == 0 && x0 == x && x > 0 && dy != 0;
    boolean alongYEdge = dy == 0 && y0 == y && y > 0 && dx != 0;
    while (true) {
      int id = y * width + x;
      if (occupied[id] || (alongXEdge && occupied[id - 1]) || (alongYEdge && occupied[id - width]))
        return false;
      if (x == endX && y == endY) return true;
      if (x == endX) {
        y += sy;
      } else if (y == endY) {
        x += sx;
      } else {
        // Compare distances to the next grid lines without dividing by the segment lengths.
        double tx = (sx > 0 ? x + 1 - x0 : x0 - x) * dy;
        double ty = (sy > 0 ? y + 1 - y0 : y0 - y) * dx;
        if (tx + epsilon < ty) {
          x += sx;
        } else if (ty + epsilon < tx) {
          y += sy;
        } else {
          // Passing a corner requires both adjoining cells to be free.
          if (occupied[id + sx] || occupied[id + sy * width]) return false;
          x += sx;
          y += sy;
        }
      }
    }
  }

  List<Translation2d> findPath(Translation2d start, Translation2d goal) {
    var a = nearest(start);
    var b = nearest(goal);
    if (a == null || b == null) return List.of();
    // A stationary turn needs only the pose. An escape still needs a guarded first waypoint.
    if (start.getX() == b.getX() && start.getY() == b.getY()) return List.of(b);
    if (clear(a, b)) return List.of(a, b);
    int from = cell(a);
    int to = cell(b);
    if (!search(from, to)) return List.of();

    // Reuse the idle heap as a reverse path. Keep endpoint cell centers available as fallbacks:
    // a shortcut from the true start or to the true goal can clip an otherwise clear corner.
    int count = 0;
    for (int id = to; id >= 0; id = parent[id]) heap[count++] = id;
    var points = new ArrayList<Translation2d>();
    points.add(a);
    double x = gridX(a);
    double y = gridY(a);
    for (int i = count - 2; i >= -1; i--) {
      double nextX = i < 0 ? gridX(b) : heap[i] % width + 0.5;
      double nextY = i < 0 ? gridY(b) : heap[i] / width + 0.5;
      if (!clear(x, y, nextX, nextY)) {
        int corner = heap[i + 1];
        points.add(center(corner));
        x = corner % width + 0.5;
        y = corner / width + 0.5;
      }
    }
    points.add(b);
    return points;
  }

  // Fixed point costs keep heap ordering reproducible in Java and C++.
  private static final long STRAIGHT = 1_000_000;
  private static final long DIAGONAL = 1_414_214;

  private boolean search(int start, int goal) {
    Arrays.fill(slot, 0);
    heapSize = 0;
    int gx = goal % width;
    int gy = goal / width;
    offer(start, -1, 0, 0);
    while (heapSize > 0) {
      int current = pop();
      if (current == goal) return true;
      int x = current % width;
      int y = current / width;
      for (int ny = Math.max(0, y - 1); ny <= Math.min(height - 1, y + 1); ny++) {
        for (int nx = Math.max(0, x - 1); nx <= Math.min(width - 1, x + 1); nx++) {
          int next = ny * width + nx;
          if (occupied[next] || slot[next] < 0) continue;
          boolean diagonal = x != nx && y != ny;
          if (diagonal && (occupied[y * width + nx] || occupied[ny * width + x])) continue;
          long g = cost[current] + (diagonal ? DIAGONAL : STRAIGHT);
          if (slot[next] > 0 && g >= cost[next]) continue;
          int dx = Math.abs(nx - gx);
          int dy = Math.abs(ny - gy);
          long h = STRAIGHT * Math.max(dx, dy) + (DIAGONAL - STRAIGHT) * Math.min(dx, dy);
          offer(next, current, g, g + h);
        }
      }
    }
    return false;
  }

  private boolean before(int a, int b) {
    if (estimate[a] != estimate[b]) return estimate[a] < estimate[b];
    if (cost[a] != cost[b]) return cost[a] > cost[b];
    return a < b;
  }

  private void place(int index, int id) {
    heap[index] = id;
    slot[id] = index;
  }

  /** Insert a cell or decrease its priority key in place. */
  private void offer(int id, int from, long g, long f) {
    parent[id] = from;
    cost[id] = g;
    estimate[id] = f;
    int i = slot[id] == 0 ? ++heapSize : slot[id];
    while (i > 1 && before(id, heap[i / 2])) {
      place(i, heap[i / 2]);
      i /= 2;
    }
    place(i, id);
  }

  private int pop() {
    int first = heap[1];
    slot[first] = -1;
    int last = heap[heapSize--];
    if (heapSize > 0) {
      int i = 1;
      while (i <= heapSize / 2) {
        int child = i * 2;
        if (child < heapSize && before(heap[child + 1], heap[child])) child++;
        if (!before(heap[child], last)) break;
        place(i, heap[child]);
        i = child;
      }
      place(i, last);
    }
    return first;
  }
}
