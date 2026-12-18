import 'dart:math' as math;

import 'package:pathplanner/util/wpimath/geometry.dart';

/// Immutable speed and steering angle shared by the simulator and preview.
class PathSimulationModuleState {
  final double speedMetersPerSecond;
  final Rotation2d angle;

  const PathSimulationModuleState({
    this.speedMetersPerSecond = 0.0,
    this.angle = const Rotation2d(),
  });

  factory PathSimulationModuleState.fromMap(Map<String, dynamic> map) {
    return PathSimulationModuleState(
      speedMetersPerSecond:
          (map['speedMetersPerSecond'] as num?)?.toDouble() ?? 0.0,
      angle: Rotation2d.fromRadians(
        (map['angleRadians'] as num?)?.toDouble() ?? 0.0,
      ),
    );
  }

  /// Returns the equivalent state that requires at most 90 degrees of
  /// steering travel from [currentAngle].
  PathSimulationModuleState optimized(Rotation2d currentAngle) {
    final delta = angle - currentAngle;
    if (delta.radians.abs() > math.pi / 2.0) {
      return PathSimulationModuleState(
        speedMetersPerSecond: -speedMetersPerSecond,
        angle: angle + Rotation2d.fromRadians(math.pi),
      );
    }
    return this;
  }

  PathSimulationModuleState interpolate(
    PathSimulationModuleState endValue,
    double t,
  ) {
    final clampedT = t.clamp(0.0, 1.0);
    return PathSimulationModuleState(
      speedMetersPerSecond:
          speedMetersPerSecond +
          (endValue.speedMetersPerSecond - speedMetersPerSecond) * clampedT,
      angle: angle.interpolate(endValue.angle, clampedT),
    );
  }

  Map<String, dynamic> toMap() => {
    'speedMetersPerSecond': speedMetersPerSecond,
    'angleRadians': angle.radians.toDouble(),
  };

  @override
  bool operator ==(Object other) {
    return other is PathSimulationModuleState &&
        other.speedMetersPerSecond == speedMetersPerSecond &&
        other.angle == angle;
  }

  @override
  int get hashCode => Object.hash(speedMetersPerSecond, angle);

  @override
  String toString() {
    return 'PathSimulationModuleState('
        'speed: ${speedMetersPerSecond.toStringAsFixed(3)}, angle: $angle)';
  }
}
