import 'dart:convert';
import 'dart:math';

import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/path/path.dart' as path_model;
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/path/waypoint.dart';
import 'package:pathplanner/robot_features/feature.dart';
import 'package:pathplanner/util/path_painter_util.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:pathplanner/widgets/editor/preview_route_color.dart';
import 'package:shared_preferences/shared_preferences.dart';

/// One occurrence of a path on the field.
///
/// Autos can reference the same path more than once. [occurrenceId] keeps
/// those references independently filterable even though their path node IDs
/// are identical.
@immutable
class PaintPath {
  final path_model.Path path;
  final String occurrenceId;
  final Set<String>? visibleNodeIds;

  PaintPath({
    required this.path,
    String? occurrenceId,
    Set<String>? visibleNodeIds,
  }) : occurrenceId = occurrenceId ?? path.name,
       visibleNodeIds = visibleNodeIds == null
           ? null
           : Set<String>.unmodifiable(visibleNodeIds);
}

/// Paints path graphs and all simulated root-to-leaf preview traversals.
class PathPainter extends CustomPainter {
  final ColorScheme colorScheme;
  final List<PaintPath> paintPaths;
  final FieldImage fieldImage;
  final SharedPreferences prefs;
  final bool simple;
  final String? hoveredOccurrenceId;
  final String? hoveredNodeId;
  final String? selectedNodeId;
  final Pose2d? autoStartingPose;
  final bool showStartingPoseHandles;
  final bool showWaypointRobotPreviews;
  final bool showEventMarkers;
  final List<PathSimulationResult> simulations;
  final Animation<double>? animation;
  final double simulationDurationSeconds;

  late final Size robotSize;
  late final Translation2d bumperOffset;
  late final double robotRadius;
  final List<Feature> robotFeatures = [];

  static double scale = 1;

  PathPainter({
    required this.colorScheme,
    required this.paintPaths,
    required this.fieldImage,
    required this.prefs,
    this.simple = false,
    this.hoveredOccurrenceId,
    this.hoveredNodeId,
    this.selectedNodeId,
    this.autoStartingPose,
    this.showStartingPoseHandles = false,
    this.showWaypointRobotPreviews = true,
    this.showEventMarkers = true,
    this.simulations = const [],
    this.animation,
    this.simulationDurationSeconds = 0,
  }) : super(repaint: animation) {
    robotSize = Size(
      prefs.getDouble(PrefsKeys.robotWidth) ?? Defaults.robotWidth,
      prefs.getDouble(PrefsKeys.robotLength) ?? Defaults.robotLength,
    );
    bumperOffset = Translation2d(
      prefs.getDouble(PrefsKeys.bumperOffsetX) ?? Defaults.bumperOffsetX,
      prefs.getDouble(PrefsKeys.bumperOffsetY) ?? Defaults.bumperOffsetY,
    );
    robotRadius =
        sqrt(
          robotSize.width * robotSize.width +
              robotSize.height * robotSize.height,
        ) /
        2.0;

    for (final featureJson
        in prefs.getStringList(PrefsKeys.robotFeatures) ??
            Defaults.robotFeatures) {
      try {
        final feature = Feature.fromJson(jsonDecode(featureJson));
        if (feature != null) {
          robotFeatures.add(feature);
        }
      } catch (_) {
        // An optional malformed robot feature must not break graph editing.
      }
    }
  }

  @override
  void paint(Canvas canvas, Size size) {
    scale = size.width / fieldImage.defaultSize.width;
    _paintGrid(canvas, size);

    for (final occurrence in paintPaths) {
      _paintBranches(occurrence, canvas);
    }
    _paintSimulationTraces(canvas);
    for (final occurrence in paintPaths) {
      for (final node in occurrence.path.nodes) {
        if (_isVisible(occurrence, node.id)) {
          _paintNode(occurrence, node, canvas);
        }
      }
    }
    if (!simple) {
      for (final occurrence in paintPaths) {
        _paintSelectedPointTowardsTarget(occurrence, canvas);
      }
    }

    final startingPose = autoStartingPose;
    if (startingPose != null) {
      _paintAutoStartingPose(canvas, startingPose);
    }
    if (showEventMarkers) _paintBranchEvents(canvas);
    _paintSimulationPreviews(canvas);
  }

  void _paintBranchEvents(Canvas canvas) {
    final groups = <Offset, List<String>>{};
    for (final simulation in simulations) {
      for (final marker in simulation.branchEventMarkers) {
        final point = PathPainterUtil.pointToPixelOffset(
          marker.pose.translation,
          scale,
          fieldImage,
        );
        groups.putIfAbsent(point, () => []).add(marker.name);
      }
    }
    for (final entry in groups.entries) {
      final point = entry.key;
      final symbol = Path()
        ..moveTo(point.dx, point.dy - 7)
        ..lineTo(point.dx + 7, point.dy)
        ..lineTo(point.dx, point.dy + 7)
        ..lineTo(point.dx - 7, point.dy)
        ..close();
      canvas.drawPath(symbol, Paint()..color = colorScheme.tertiary);
      canvas.drawPath(
        symbol,
        Paint()
          ..color = colorScheme.onTertiary
          ..style = PaintingStyle.stroke
          ..strokeWidth = 1.5,
      );
      if (!simple) {
        final text = TextPainter(
          text: TextSpan(
            text: entry.value.join(', '),
            style: TextStyle(
              color: colorScheme.onSurface,
              backgroundColor: colorScheme.surface,
              fontSize: 12,
            ),
          ),
          textDirection: TextDirection.ltr,
        )..layout(maxWidth: 220);
        text.paint(canvas, point + const Offset(10, -8));
      }
    }
  }

  void _paintSimulationTraces(Canvas canvas) {
    for (
      var traversalIndex = 0;
      traversalIndex < simulations.length;
      traversalIndex++
    ) {
      final simulation = simulations[traversalIndex];
      final trace = Path();
      for (
        var sampleIndex = 0;
        sampleIndex < simulation.samples.length;
        sampleIndex++
      ) {
        final point = PathPainterUtil.pointToPixelOffset(
          simulation.samples[sampleIndex].pose.translation,
          scale,
          fieldImage,
        );
        if (sampleIndex == 0) {
          trace.moveTo(point.dx, point.dy);
        } else {
          trace.lineTo(point.dx, point.dy);
        }
      }
      canvas.drawPath(
        trace,
        Paint()
          ..style = PaintingStyle.stroke
          ..strokeWidth = 2
          ..strokeCap = StrokeCap.round
          ..strokeJoin = StrokeJoin.round
          ..color = previewRouteColor(
            colorScheme,
            traversalIndex,
          ).withAlpha(150),
      );
    }
  }

  void _paintSimulationPreviews(Canvas canvas) {
    if (simulations.isEmpty) {
      return;
    }
    final time = (animation?.value ?? 0) * simulationDurationSeconds;
    for (
      var traversalIndex = 0;
      traversalIndex < simulations.length;
      traversalIndex++
    ) {
      final simulation = simulations[traversalIndex];
      final sample = simulation.sampleAt(
        time.clamp(0, simulation.totalTimeSeconds).toDouble(),
      );
      final color = previewRouteColor(colorScheme, traversalIndex);
      _paintRobotModules(canvas, sample, color);
      PathPainterUtil.paintRobotOutline(
        sample.pose,
        fieldImage,
        robotSize,
        bumperOffset,
        scale,
        canvas,
        color,
        colorScheme.surfaceContainer.withAlpha(190),
        robotFeatures,
        showDetails:
            prefs.getBool(PrefsKeys.showRobotDetails) ??
            Defaults.showRobotDetails,
      );
    }
  }

  void _paintRobotModules(
    Canvas canvas,
    PathSimulationSample sample,
    Color color,
  ) {
    final locations = <Translation2d>[
      Translation2d(
        prefs.getDouble(PrefsKeys.flModuleX) ?? Defaults.flModuleX,
        prefs.getDouble(PrefsKeys.flModuleY) ?? Defaults.flModuleY,
      ),
      Translation2d(
        prefs.getDouble(PrefsKeys.frModuleX) ?? Defaults.frModuleX,
        prefs.getDouble(PrefsKeys.frModuleY) ?? Defaults.frModuleY,
      ),
      Translation2d(
        prefs.getDouble(PrefsKeys.blModuleX) ?? Defaults.blModuleX,
        prefs.getDouble(PrefsKeys.blModuleY) ?? Defaults.blModuleY,
      ),
      Translation2d(
        prefs.getDouble(PrefsKeys.brModuleX) ?? Defaults.brModuleX,
        prefs.getDouble(PrefsKeys.brModuleY) ?? Defaults.brModuleY,
      ),
    ];
    final moduleCount = min(locations.length, sample.moduleStates.length);
    final modulePoses = <Pose2d>[
      for (var index = 0; index < moduleCount; index++)
        Pose2d(
          sample.pose.translation +
              locations[index].rotateBy(sample.pose.rotation),
          sample.pose.rotation + sample.moduleStates[index].angle,
        ),
    ];
    PathPainterUtil.paintRobotModules(
      modulePoses,
      fieldImage,
      scale,
      canvas,
      color,
    );
  }

  void _paintBranches(PaintPath occurrence, Canvas canvas) {
    final path = occurrence.path;
    final groups = <(String, String), List<path_model.PathBranch>>{};
    for (final branch in path.branches) {
      if (!_isVisible(occurrence, branch.sourceId) ||
          !_isVisible(occurrence, branch.targetId)) {
        continue;
      }
      groups
          .putIfAbsent((branch.sourceId, branch.targetId), () => [])
          .add(branch);
    }

    for (final branches in groups.values) {
      for (var index = 0; index < branches.length; index++) {
        final branch = branches[index];
        final source = path.nodeById(branch.sourceId);
        final target = path.nodeById(branch.targetId);
        if (source == null || target == null) {
          continue;
        }
        final start = PathPainterUtil.pointToPixelOffset(
          source.waypoint.position,
          scale,
          fieldImage,
        );
        final end = PathPainterUtil.pointToPixelOffset(
          target.waypoint.position,
          scale,
          fieldImage,
        );
        final vector = end - start;
        final distance = vector.distance;
        final normal = distance <= 0
            ? Offset.zero
            : Offset(-vector.dy / distance, vector.dx / distance);
        final parallelOffset = (index - (branches.length - 1) / 2) * 6.0;
        _paintDottedLine(
          canvas,
          start + normal * parallelOffset,
          end + normal * parallelOffset,
          simple && occurrence.occurrenceId == hoveredOccurrenceId
              ? Colors.orange
              : Colors.grey.shade600,
        );
      }
    }
  }

  bool _isVisible(PaintPath occurrence, String nodeId) =>
      occurrence.visibleNodeIds?.contains(nodeId) ?? true;

  void _paintDottedLine(Canvas canvas, Offset start, Offset end, Color color) {
    final vector = end - start;
    final distance = vector.distance;
    if (distance <= 0) {
      return;
    }
    final unit = vector / distance;
    final paint = Paint()
      ..style = PaintingStyle.stroke
      ..strokeWidth = 2
      ..strokeCap = StrokeCap.round
      ..color = color;
    const dash = 4.0;
    const gap = 5.0;
    for (double offset = 0; offset < distance; offset += dash + gap) {
      canvas.drawLine(
        start + unit * offset,
        start + unit * min(distance, offset + dash),
        paint,
      );
    }
  }

  void _paintNode(
    PaintPath occurrence,
    path_model.PathNode node,
    Canvas canvas,
  ) {
    final waypoint = node.waypoint;
    final center = PathPainterUtil.pointToPixelOffset(
      waypoint.position,
      scale,
      fieldImage,
    );
    final color = _nodeColor(occurrence, node);

    if (waypoint is PoseWaypoint && showWaypointRobotPreviews) {
      PathPainterUtil.paintRobotOutline(
        Pose2d(waypoint.position, waypoint.rotation),
        fieldImage,
        robotSize,
        bumperOffset,
        scale,
        canvas,
        color.withAlpha(160),
        colorScheme.surfaceContainer,
        robotFeatures,
        showDetails:
            prefs.getBool(PrefsKeys.showRobotDetails) ??
            Defaults.showRobotDetails,
      );
    } else if (waypoint is TranslationWaypoint ||
        waypoint is PointTowardsWaypoint) {
      canvas.drawCircle(
        center,
        PathPainterUtil.metersToPixels(robotRadius, scale, fieldImage),
        Paint()
          ..style = PaintingStyle.stroke
          ..strokeWidth = 2
          ..color = color.withAlpha(160),
      );
    }

    final roots = occurrence.path.rootNodes;
    final leaves = occurrence.path.leafNodes;
    final isRoot = roots.any((root) => root.id == node.id);
    final isLeaf = leaves.any((leaf) => leaf.id == node.id);
    final radius = PathPainterUtil.uiPointSizeToPixels(25, scale, fieldImage);

    if (isRoot && isLeaf && !_isHighlighted(occurrence, node.id)) {
      canvas.drawCircle(center, radius, Paint()..color = Colors.green);
      canvas.drawCircle(center, radius * 0.45, Paint()..color = Colors.red);
    } else {
      canvas.drawCircle(center, radius, Paint()..color = color);
    }
    canvas.drawCircle(
      center,
      radius,
      Paint()
        ..style = PaintingStyle.stroke
        ..strokeWidth = 2
        ..color = colorScheme.surfaceContainer,
    );
    if (!simple && waypoint is PoseWaypoint) {
      _paintPoseHeadingHandle(canvas, waypoint, color);
    }
  }

  void _paintSelectedPointTowardsTarget(PaintPath occurrence, Canvas canvas) {
    final nodeId = selectedNodeId;
    if (nodeId == null || !_isVisible(occurrence, nodeId)) {
      return;
    }
    final waypoint = occurrence.path.nodeById(nodeId)?.waypoint;
    if (waypoint is! PointTowardsWaypoint) {
      return;
    }

    final center = PathPainterUtil.pointToPixelOffset(
      waypoint.targetPosition,
      scale,
      fieldImage,
    );
    canvas.drawCircle(
      center,
      PathPainterUtil.uiPointSizeToPixels(25, scale, fieldImage),
      Paint()..color = Colors.orange,
    );
    canvas.drawCircle(
      center,
      PathPainterUtil.uiPointSizeToPixels(40, scale, fieldImage),
      Paint()
        ..style = PaintingStyle.stroke
        ..strokeWidth = 3
        ..color = Colors.orange,
    );
  }

  void _paintPoseHeadingHandle(
    Canvas canvas,
    PoseWaypoint waypoint,
    Color color,
  ) {
    final handlePosition =
        waypoint.position +
        Translation2d(
          robotSize.height / 2 + bumperOffset.x,
          bumperOffset.y,
        ).rotateBy(waypoint.rotation);
    final handle = PathPainterUtil.pointToPixelOffset(
      handlePosition,
      scale,
      fieldImage,
    );
    final radius = PathPainterUtil.uiPointSizeToPixels(14, scale, fieldImage);
    canvas.drawCircle(handle, radius, Paint()..color = color);
    canvas.drawCircle(
      handle,
      radius,
      Paint()
        ..style = PaintingStyle.stroke
        ..strokeWidth = 2
        ..color = colorScheme.surfaceContainer,
    );
  }

  bool _isHighlighted(PaintPath occurrence, String nodeId) =>
      (!simple && (nodeId == selectedNodeId || nodeId == hoveredNodeId)) ||
      (simple && occurrence.occurrenceId == hoveredOccurrenceId);

  Color _nodeColor(PaintPath occurrence, path_model.PathNode node) {
    if (!simple && node.id == selectedNodeId) {
      return Colors.orange;
    }
    if (!simple && node.id == hoveredNodeId) {
      return Colors.deepPurpleAccent;
    }
    if (simple && occurrence.occurrenceId == hoveredOccurrenceId) {
      return Colors.orange;
    }
    if (occurrence.path.rootNodes.any((root) => root.id == node.id)) {
      return Colors.green;
    }
    if (occurrence.path.leafNodes.any((leaf) => leaf.id == node.id)) {
      return Colors.red;
    }
    return colorScheme.secondary;
  }

  void _paintAutoStartingPose(Canvas canvas, Pose2d pose) {
    const color = Colors.green;
    PathPainterUtil.paintRobotOutline(
      pose,
      fieldImage,
      robotSize,
      bumperOffset,
      scale,
      canvas,
      color.withAlpha(190),
      colorScheme.surfaceContainer.withAlpha(120),
      robotFeatures,
      showDetails: false,
    );
    if (!showStartingPoseHandles) {
      return;
    }

    final center = PathPainterUtil.pointToPixelOffset(
      pose.translation,
      scale,
      fieldImage,
    );
    final handlePosition =
        pose.translation +
        Translation2d(
          robotSize.height / 2 + bumperOffset.x,
          bumperOffset.y,
        ).rotateBy(pose.rotation);
    final handle = PathPainterUtil.pointToPixelOffset(
      handlePosition,
      scale,
      fieldImage,
    );
    final anchorRadius = PathPainterUtil.uiPointSizeToPixels(
      20,
      scale,
      fieldImage,
    );
    final rotationRadius = PathPainterUtil.uiPointSizeToPixels(
      14,
      scale,
      fieldImage,
    );
    canvas.drawCircle(center, anchorRadius, Paint()..color = color);
    canvas.drawCircle(handle, rotationRadius, Paint()..color = color);
    for (final circle in [(center, anchorRadius), (handle, rotationRadius)]) {
      canvas.drawCircle(
        circle.$1,
        circle.$2,
        Paint()
          ..style = PaintingStyle.stroke
          ..strokeWidth = 2
          ..color = colorScheme.surfaceContainer,
      );
    }
  }

  void _paintGrid(Canvas canvas, Size size) {
    if (!(prefs.getBool(PrefsKeys.showGrid) ?? Defaults.showGrid)) {
      return;
    }
    final paint = Paint()
      ..color = colorScheme.secondary.withAlpha(50)
      ..strokeWidth = 1;
    final spacing = PathPainterUtil.metersToPixels(0.5, scale, fieldImage);
    for (double x = size.width / 2; x <= size.width; x += spacing) {
      canvas.drawLine(Offset(x, 0), Offset(x, size.height), paint);
    }
    for (double x = size.width / 2 - spacing; x >= 0; x -= spacing) {
      canvas.drawLine(Offset(x, 0), Offset(x, size.height), paint);
    }
    for (double y = size.height / 2; y <= size.height; y += spacing) {
      canvas.drawLine(Offset(0, y), Offset(size.width, y), paint);
    }
    for (double y = size.height / 2 - spacing; y >= 0; y -= spacing) {
      canvas.drawLine(Offset(0, y), Offset(size.width, y), paint);
    }
  }

  @override
  bool shouldRepaint(covariant PathPainter oldDelegate) => true;
}
