package frc.robot;

import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPlannerPath.Branch;
import com.pathplanner.lib.path.PathPlannerPath.Node;
import org.wpilib.math.geometry.Rotation2d;

/** A fork with two approaches to the same destination, built entirely in robot code. */
final class TeleopPath {
  private TeleopPath() {}

  static PathPlannerPath create() {
    var fork = Node.translation(-4, 0);
    var finish = Node.pose(-1, 0, Rotation2d.ZERO).withEndTolerance(0.05, Rotation2d.fromDegrees(2));
    return PathPlannerPath.startAt(Node.translation(-6, 0))
        .withWaypoint(fork)
        .withBranch(Branch.from(fork).to(Node.translation(-3, 1))
            .withCondition("TakeLeft")
            .withWaypoint(Node.translation(-2, 2), 0.6)
            .withEventAt(0.5, "TeleopMidpoint")
            .withWaypoint(finish))
        .withBranch(Branch.from(fork).to(Node.translation(-3, -1))
            .withHandoffDistance(0.3)
            .withWaypoint(Node.translation(-2, -2), 0.6)
            .withEventAt(0.5, "TeleopMidpoint")
            .withWaypoint(finish))
        .build();
  }
}
