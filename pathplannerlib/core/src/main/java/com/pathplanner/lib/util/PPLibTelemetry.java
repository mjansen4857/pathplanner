package com.pathplanner.lib.util;

import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.networktables.StructPublisher;

/** Publishes live path following data for the PathPlanner GUI. */
public final class PPLibTelemetry {
  private static boolean competitionMode;

  private PPLibTelemetry() {}

  private static class Topics {
    static final NetworkTableInstance nt = NetworkTableInstance.getDefault();
    static final StructPublisher<Pose2d> robot =
        nt.getStructTopic("/PathPlanner/currentPose", Pose2d.struct).publish();
    static final StructPublisher<Pose2d> target =
        nt.getStructTopic("/PathPlanner/targetPose", Pose2d.struct).publish();
    static final StructArrayPublisher<Pose2d> path =
        nt.getStructArrayTopic("/PathPlanner/activePath", Pose2d.struct).publish();
    static final DoubleArrayPublisher vel = nt.getDoubleArrayTopic("/PathPlanner/vel").publish();
  }

  /** Disables NetworkTables path telemetry. */
  public static void enableCompetitionMode() {
    competitionMode = true;
  }

  /** Publishes the measured and commanded robot motion for one drive tick. */
  public static void update(
      Pose2d robot,
      Pose2d target,
      List<Pose2d> segment,
      ChassisVelocities measured,
      ChassisVelocities commanded) {
    if (!competitionMode) {
      Topics.robot.set(robot);
      Topics.target.set(target);
      Topics.path.set(segment.toArray(Pose2d[]::new));
      Topics.vel.set(
          new double[] {
            Math.hypot(measured.vx, measured.vy),
            Math.hypot(commanded.vx, commanded.vy),
            measured.omega,
            commanded.omega
          });
    }
  }

  /** Removes a completed or interrupted path from the GUI. */
  public static void clearPath() {
    if (!competitionMode) {
      Topics.path.set(new Pose2d[0]);
    }
  }
}
