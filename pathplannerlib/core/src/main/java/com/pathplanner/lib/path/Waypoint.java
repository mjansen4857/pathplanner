package com.pathplanner.lib.path;

import static com.pathplanner.lib.path.GraphJson.*;

import com.pathplanner.lib.util.FlippingUtil;
import java.util.List;
import java.util.Objects;
import org.json.simple.JSONObject;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** A swerve target. Linear units are meters and angular units are radians. */
public record Waypoint(
    Type type,
    Translation2d position,
    Rotation2d rotation,
    Translation2d targetPosition,
    boolean unprofiled,
    Limits limits,
    List<String> events) {
  public enum Type {
    POSE,
    TRANSLATION,
    POINT_TOWARDS
  }

  public record Limits(
      double maxVelocity, double maxAngularVelocity, double maxAngularAcceleration) {
    public static final Limits DEFAULT = new Limits(3, Math.toRadians(540), Math.toRadians(720));

    public Limits {
      nonnegative(maxVelocity, "maxVelocity");
      nonnegative(maxAngularVelocity, "maxAngularVelocity");
      nonnegative(maxAngularAcceleration, "maxAngularAcceleration");
    }
  }

  /** Rotation is the fixed heading for a pose and the angular offset for a point-towards target. */
  public Waypoint {
    Objects.requireNonNull(type);
    finitePosition(position);
    Objects.requireNonNull(rotation);
    if (!Double.isFinite(rotation.getRadians()))
      throw new IllegalArgumentException("Invalid rotation");
    if (type == Type.POINT_TOWARDS) finitePosition(targetPosition);
    else unprofiled = false;
    Objects.requireNonNull(limits);
    events = checkedNames(events);
  }

  public static Waypoint translation(Translation2d p, Limits limits) {
    return new Waypoint(Type.TRANSLATION, p, Rotation2d.ZERO, null, false, limits, List.of());
  }

  public static Waypoint pose(Translation2d p, Rotation2d heading, Limits limits) {
    return new Waypoint(Type.POSE, p, heading, null, false, limits, List.of());
  }

  public static Waypoint pointTowards(
      Translation2d p, Translation2d target, Rotation2d offset, boolean unprofiled, Limits limits) {
    return new Waypoint(Type.POINT_TOWARDS, p, offset, target, unprofiled, limits, List.of());
  }

  static Waypoint fromJson(JSONObject json) {
    var pos = GraphJson.position(json, "position");
    var limits =
        new Limits(
            number(json, "maxVelocity", 3),
            Math.toRadians(number(json, "maxAngularVelocity", 540)),
            Math.toRadians(number(json, "maxAngularAcceleration", 720)));
    var events = names(json);
    return switch (string(json, "type")) {
      case "pose" ->
          new Waypoint(
              Type.POSE,
              pos,
              Rotation2d.fromRadians(number(object(json.get("rotation"), "rotation"), "value")),
              null,
              false,
              limits,
              events);
      case "translation" ->
          new Waypoint(Type.TRANSLATION, pos, Rotation2d.ZERO, null, false, limits, events);
      case "pointTowards" ->
          new Waypoint(
              Type.POINT_TOWARDS,
              pos,
              Rotation2d.fromDegrees(number(json, "rotationOffset", 0)),
              GraphJson.position(json, "targetPosition"),
              bool(json, "unprofiled", false),
              limits,
              events);
      default -> throw new IllegalArgumentException("Unknown waypoint type " + json.get("type"));
    };
  }

  /**
   * Heading requested at the measured robot position, or the supplied heading for a translation.
   */
  public Rotation2d headingAt(Translation2d robotPosition, Rotation2d heldHeading) {
    return switch (type) {
      case POSE -> rotation;
      case TRANSLATION -> heldHeading;
      case POINT_TOWARDS ->
          targetPosition
              .minus(robotPosition)
              .getAngle()
              .map(a -> a.plus(rotation))
              .orElse(heldHeading);
    };
  }

  Waypoint flipped() {
    Rotation2d angle = rotation;
    if (type == Type.POSE) angle = FlippingUtil.flipFieldRotation(rotation);
    if (type == Type.POINT_TOWARDS
        && FlippingUtil.symmetryType == FlippingUtil.FieldSymmetry.kMirrored) {
      angle = rotation.unaryMinus();
    }
    return new Waypoint(
        type,
        FlippingUtil.flipFieldPosition(position),
        angle,
        targetPosition == null ? null : FlippingUtil.flipFieldPosition(targetPosition),
        unprofiled,
        limits,
        events);
  }
}
