import 'dart:math' as math;

import 'package:flutter/foundation.dart';
import 'package:flutter/services.dart';
import 'package:material_ui/material_ui.dart';
import 'package:multi_split_view/multi_split_view.dart';
import 'package:pathplanner/auto/auto_preview_selection.dart';
import 'package:pathplanner/auto/choreo_trajectory.dart';
import 'package:pathplanner/auto/pathplanner_auto.dart';
import 'package:pathplanner/config/robot_config.dart';
import 'package:pathplanner/path/path.dart' as path_model;
import 'package:pathplanner/path/simulation/auto_simulator.dart';
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/services/log.dart';
import 'package:pathplanner/util/path_painter_util.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/editor/path_painter.dart';
import 'package:pathplanner/widgets/editor/preview_seekbar.dart';
import 'package:pathplanner/widgets/editor/simulation_export_button.dart';
import 'package:pathplanner/widgets/editor/split_field_clipper.dart';
import 'package:pathplanner/widgets/editor/tree_widgets/auto_tree.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';
import 'package:undo/undo.dart';

/// Split field/graph editor for autos.
class SplitAutoEditor extends StatefulWidget {
  final SharedPreferences prefs;
  final PathPlannerAuto auto;
  final List<path_model.Path> allPaths;
  final List<String> allPathNames;
  final VoidCallback? onAutoChanged;
  final FieldImage fieldImage;
  final ChangeStack undoStack;
  final ValueChanged<String?>? onEditPathPressed;
  final Future<List<PathSimulationResult>> Function(
    PathPlannerAuto auto,
    List<path_model.Path> paths,
    Set<String> selectedNodeIds,
    RobotConfig config, {
    required Map<String, PathSimulationResult> choreoTrajectories,
  })
  simulateAuto;

  const SplitAutoEditor({
    super.key,
    required this.prefs,
    required this.auto,
    required this.allPaths,
    required this.allPathNames,
    required this.fieldImage,
    required this.undoStack,
    this.onAutoChanged,
    this.onEditPathPressed,
    this.simulateAuto = AutoSimulator.simulateAutoInBackground,
  });

  @override
  State<SplitAutoEditor> createState() => _SplitAutoEditorState();
}

class _SplitAutoEditorState extends State<SplitAutoEditor>
    with SingleTickerProviderStateMixin {
  final MultiSplitViewController _controller = MultiSplitViewController();
  late final AnimationController _previewController;
  List<PathSimulationResult> _simulations = const [];
  bool _isSimulating = false;
  Map<String, PathSimulationResult> _choreoTrajectories = const {};
  Future<Map<String, PathSimulationResult>>? _loadingChoreo;
  double _previewDuration = 0;
  double? _pausedTimeSeconds;
  int _previewGeneration = 0;
  late bool _treeOnRight;
  String? _hoveredAutoNodeId;
  Offset? _panDownPosition;
  bool _draggingStartingPosition = false;
  bool _draggingStartingRotation = false;
  _StartingPoseSnapshot? _startingPoseBeforeDrag;
  late final Size _robotSize;
  late final Translation2d _bumperOffset;

  @override
  void initState() {
    super.initState();
    _previewController = AnimationController(vsync: this, value: 0);
    _treeOnRight =
        widget.prefs.getBool(PrefsKeys.treeOnRight) ?? Defaults.treeOnRight;
    _robotSize = Size(
      widget.prefs.getDouble(PrefsKeys.robotWidth) ?? Defaults.robotWidth,
      widget.prefs.getDouble(PrefsKeys.robotLength) ?? Defaults.robotLength,
    );
    _bumperOffset = Translation2d(
      widget.prefs.getDouble(PrefsKeys.bumperOffsetX) ?? Defaults.bumperOffsetX,
      widget.prefs.getDouble(PrefsKeys.bumperOffsetY) ?? Defaults.bumperOffsetY,
    );
    final treeWeight =
        widget.prefs.getDouble(PrefsKeys.editorTreeWeight) ??
        Defaults.editorTreeWeight;
    _controller.areas = [
      Area(flex: _treeOnRight ? 1 - treeWeight : treeWeight, min: 0.4),
      Area(flex: _treeOnRight ? treeWeight : 1 - treeWeight, min: 0.4),
    ];
    _restorePreview();
  }

  @override
  void didUpdateWidget(covariant SplitAutoEditor oldWidget) {
    super.didUpdateWidget(oldWidget);
    if (!identical(widget.auto, oldWidget.auto)) {
      _hoveredAutoNodeId = null;
      _restorePreview();
    } else if (widget.auto.previewNodeIds.isNotEmpty &&
        (!listEquals(widget.allPaths, oldWidget.allPaths) ||
            widget.prefs != oldWidget.prefs)) {
      _simulateAuto();
    }
  }

  @override
  void dispose() {
    _previewController.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    final colorScheme = Theme.of(context).colorScheme;
    final (paths, choreo) = _visiblePathOccurrences();
    final selectedIds = widget.auto.previewNodeIds;

    final seekbar = PreviewSeekbar(
      previewController: _previewController,
      onPauseStateChanged: (paused) {
        _pausedTimeSeconds = paused
            ? _previewController.value * _previewDuration
            : null;
      },
      totalPathTime: _previewDuration,
      enabled: _previewDuration > 0,
    );
    final graph = Card(
      margin: EdgeInsets.zero,
      elevation: 4,
      color: colorScheme.surface,
      surfaceTintColor: colorScheme.surfaceTint,
      shape: RoundedRectangleBorder(
        borderRadius: BorderRadius.only(
          topLeft: _treeOnRight ? const Radius.circular(12) : Radius.zero,
          topRight: _treeOnRight ? Radius.zero : const Radius.circular(12),
          bottomLeft: _treeOnRight ? const Radius.circular(12) : Radius.zero,
          bottomRight: _treeOnRight ? Radius.zero : const Radius.circular(12),
        ),
      ),
      child: Padding(
        padding: const EdgeInsets.all(8),
        child: AutoTree(
          auto: widget.auto,
          previewTimes: [
            for (final route in _simulations) route.totalTimeSeconds,
          ],
          allPathNames: widget.allPathNames,
          choreoTrajectories: _choreoTrajectories,
          onRefreshChoreoTrajectories: _refreshChoreoTrajectories,
          undoStack: widget.undoStack,
          selectedPreviewNodeIds: selectedIds,
          enabledPreviewNodeIds: widget.auto.eligiblePreviewNodeIds,
          onPreviewToggled: _toggleNodePreview,
          onNodeHovered: (nodeId) {
            setState(() => _hoveredAutoNodeId = nodeId);
          },
          onAutoChanged: _onAutoChanged,
          onEditPathPressed: widget.onEditPathPressed,
          exportButton: SimulationExportButton(
            name: widget.auto.name,
            fieldImage: widget.fieldImage,
            routes: _simulations,
            prefs: widget.prefs,
            isSimulating: _isSimulating,
            needsPreviewSelection: selectedIds.isEmpty,
          ),
          onSideSwapped: _swapTreeSide,
        ),
      ),
    );

    return Stack(
      children: [
        Positioned.fill(
          child: ClipRect(
            clipper: SplitFieldClipper(
              controller: _controller,
              fieldOnRight: !_treeOnRight,
            ),
            child: InteractiveViewer(
              maxScale: 10,
              boundaryMargin: const EdgeInsets.all(200),
              child: Padding(
                padding: const EdgeInsets.fromLTRB(24, 24, 24, 64),
                child: Center(
                  child: AspectRatio(
                    aspectRatio:
                        widget.fieldImage.defaultSize.width /
                        widget.fieldImage.defaultSize.height,
                    child: GestureDetector(
                      key: const ValueKey('autoFieldGesture'),
                      behavior: HitTestBehavior.opaque,
                      onTapDown: (_) =>
                          FocusManager.instance.primaryFocus?.unfocus(),
                      onPanDown: (details) =>
                          _panDownPosition = details.localPosition,
                      onPanStart: _handlePanStart,
                      onPanUpdate: _handlePanUpdate,
                      onPanEnd: (_) => _finishStartingPoseDrag(),
                      onPanCancel: _finishStartingPoseDrag,
                      child: Stack(
                        children: [
                          widget.fieldImage.getWidget(),
                          Positioned.fill(
                            child: CustomPaint(
                              painter: PathPainter(
                                colorScheme: colorScheme,
                                paintPaths: paths,
                                choreoTrajectories: choreo,
                                fieldImage: widget.fieldImage,
                                prefs: widget.prefs,
                                simple: true,
                                hoveredOccurrenceId: _hoveredAutoNodeId,
                                autoStartingPose: widget.auto.startingPose,
                                showStartingPoseHandles: true,
                                showWaypointRobotPreviews: false,
                                showEventMarkers: false,
                                simulations: _simulations,
                                animation: _previewController.view,
                                simulationDurationSeconds: _previewDuration,
                              ),
                            ),
                          ),
                        ],
                      ),
                    ),
                  ),
                ),
              ),
            ),
          ),
        ),
        MultiSplitViewTheme(
          data: MultiSplitViewThemeData(
            dividerPainter: DividerPainters.grooved1(
              color: colorScheme.surfaceContainerHighest,
              highlightedColor: colorScheme.primary,
            ),
          ),
          child: MultiSplitView(
            axis: Axis.horizontal,
            controller: _controller,
            onDividerDragUpdate: (_) {
              final newWeight = _treeOnRight
                  ? _controller.areas[1].flex
                  : _controller.areas[0].flex;
              widget.prefs.setDouble(
                PrefsKeys.editorTreeWeight,
                newWeight ?? Defaults.editorTreeWeight,
              );
            },
            builder: (context, area) => (_treeOnRight
                ? [seekbar, graph]
                : [graph, seekbar])[area.index],
          ),
        ),
      ],
    );
  }

  void _restorePreview() {
    final auto = widget.auto;
    auto.reconcileNodePreviews(auto.previewStartId);
    _pausedTimeSeconds = null;
    _choreoTrajectories = const {};
    final filenames = auto.choreoTrajectoryNames;
    _loadingChoreo = filenames.isEmpty
        ? null
        : loadChoreoTrajectories(
            auto.fs.directory(auto.autoDir),
            filenames: filenames,
          );
    _simulateAuto();
  }

  // Re-scan when picking so new Choreo exports appear without reopening the auto.
  Future<Map<String, PathSimulationResult>> _refreshChoreoTrajectories() async {
    final auto = widget.auto;
    final trajectories = await loadChoreoTrajectories(
      auto.fs.directory(auto.autoDir),
    );
    if (!mounted || !identical(auto, widget.auto)) return const {};
    setState(() => _choreoTrajectories = trajectories);
    // Opening the picker should leave unrelated playback running.
    if (_loadingChoreo != null ||
        auto.nodes.whereType<ExternalCommandAutoNode>().any(
          (node) => node.previewEnabled && node.choreoTrajectory != null,
        )) {
      _loadingChoreo = null;
      _simulateAuto();
    }
    return trajectories;
  }

  void _toggleNodePreview(String nodeId) {
    final auto = widget.auto;
    widget.undoStack.add(
      Change<Set<String>>(
        auto.previewNodeIds,
        () {
          auto.toggleNodePreview(nodeId);
          _onAutoChanged();
        },
        (previous) {
          for (final node in auto.nodes) {
            node.previewEnabled = previous.contains(node.id);
          }
          _onAutoChanged();
        },
      ),
    );
  }

  void _onAutoChanged() {
    widget.onAutoChanged?.call();
    _simulateAuto();
  }

  Future<void> _simulateAuto() async {
    final generation = ++_previewGeneration;
    final selectedIds = widget.auto.previewNodeIds;
    if (selectedIds.isEmpty) {
      _pausedTimeSeconds = null;
    } else if (_pausedTimeSeconds != null && _previewDuration > 0) {
      // Scrubbing can change the playhead while playback is already paused.
      _pausedTimeSeconds = _previewController.value * _previewDuration;
    }
    _previewController.reset();
    setState(() {
      _isSimulating = selectedIds.isNotEmpty;
      _simulations = const [];
      _previewDuration = 0;
    });
    final loading = _loadingChoreo;
    if (loading != null) {
      final trajectories = await loading;
      if (!mounted || generation != _previewGeneration) return;
      _loadingChoreo = null;
      setState(() => _choreoTrajectories = trajectories);
    }
    if (selectedIds.isEmpty) return;

    late final List<PathSimulationResult> routes;
    try {
      routes = await widget.simulateAuto(
        widget.auto,
        widget.allPaths,
        selectedIds,
        RobotConfig.fromPrefs(widget.prefs),
        choreoTrajectories: _choreoTrajectories,
      );
    } catch (error, stack) {
      Log.warning('Failed to preview auto', error, stack);
      routes = const [];
    }
    if (!mounted || generation != _previewGeneration) return;

    setState(() {
      _isSimulating = false;
      _simulations = routes;
      _previewDuration = routes.fold(
        0.0,
        (longest, route) => math.max(longest, route.totalTimeSeconds),
      );
    });
    if (_previewDuration == 0) return;
    _previewController.duration = Duration(
      microseconds: (_previewDuration * Duration.microsecondsPerSecond)
          .clamp(1, 0x7fffffffffffffff)
          .round(),
    );
    final pausedTime = _pausedTimeSeconds;
    if (pausedTime != null) {
      _previewController.value = (pausedTime / _previewDuration).clamp(
        0.0,
        1.0,
      );
    } else {
      _previewController.repeat();
    }
  }

  /// Resolves paths by auto-node occurrence, rather than collapsing them by
  /// path name. This makes predecessor filtering deterministic even when two
  /// auto nodes reference the same path.
  (List<PaintPath>, Map<String, PathSimulationResult>)
  _visiblePathOccurrences() {
    final hoveredId = _hoveredAutoNodeId;
    final visibleNodeIds = hoveredId == null
        ? {for (final node in widget.auto.nodes) node.id}
        : widget.auto.reverseReachableNodeIds(hoveredId);
    final occurrences = <PaintPath>[];
    final choreo = <String, PathSimulationResult>{};
    for (final node in widget.auto.nodes) {
      if (!visibleNodeIds.contains(node.id)) continue;
      if (node is ExternalCommandAutoNode) {
        final trajectory = _choreoTrajectories[node.choreoTrajectory];
        if (trajectory != null) choreo[node.id] = trajectory;
        continue;
      }
      if (node is! PathAutoNode) continue;
      final pathName = node.pathName;
      if (pathName == null) {
        continue;
      }
      path_model.Path? resolved;
      for (final candidate in widget.allPaths) {
        if (candidate.name == pathName) {
          resolved = candidate;
          break;
        }
      }
      if (resolved != null) {
        occurrences.add(PaintPath(path: resolved, occurrenceId: node.id));
      }
    }
    // Duplicate auto nodes can reference the exact same path geometry. Paint
    // the hovered occurrence last so a later unhighlighted duplicate cannot
    // cover its highlighted waypoints.
    if (hoveredId != null) {
      final hoveredIndex = occurrences.indexWhere(
        (occurrence) => occurrence.occurrenceId == hoveredId,
      );
      if (hoveredIndex >= 0 && hoveredIndex != occurrences.length - 1) {
        occurrences.add(occurrences.removeAt(hoveredIndex));
      }
    }
    return (occurrences, choreo);
  }

  void _swapTreeSide() {
    setState(() {
      _treeOnRight = !_treeOnRight;
      widget.prefs.setBool(PrefsKeys.treeOnRight, _treeOnRight);
      _controller.areas = _controller.areas.reversed.toList();
    });
  }

  void _handlePanStart(DragStartDetails details) {
    final localPosition = _panDownPosition ?? details.localPosition;
    _panDownPosition = null;
    final pointer = Translation2d(
      _xPixelsToMeters(localPosition.dx),
      _yPixelsToMeters(localPosition.dy),
    );
    final pose = widget.auto.startingPose;
    final rotationHandle = _startingRotationHandlePosition(pose);
    final rotationRadius = _pixelsToMeters(
      PathPainterUtil.uiPointSizeToPixels(
        16,
        PathPainter.scale,
        widget.fieldImage,
      ),
    );
    final positionRadius = _pixelsToMeters(
      PathPainterUtil.uiPointSizeToPixels(
        25,
        PathPainter.scale,
        widget.fieldImage,
      ),
    );

    if (rotationHandle.getDistance(pointer) < rotationRadius) {
      _startingPoseBeforeDrag = _StartingPoseSnapshot(
        pose,
        widget.auto.startingPoseInitialized,
      );
      _draggingStartingRotation = true;
    } else if (pose.translation.getDistance(pointer) < positionRadius) {
      _startingPoseBeforeDrag = _StartingPoseSnapshot(
        pose,
        widget.auto.startingPoseInitialized,
      );
      _draggingStartingPosition = true;
    }
  }

  void _handlePanUpdate(DragUpdateDetails details) {
    if (_draggingStartingRotation) {
      final x = _xPixelsToMeters(details.localPosition.dx);
      final y = _yPixelsToMeters(details.localPosition.dy);
      final pose = widget.auto.startingPose;
      setState(() {
        widget.auto.startingPose = Pose2d(
          pose.translation,
          Rotation2d.fromComponents(x - pose.x, y - pose.y),
        );
      });
      return;
    }
    if (!_draggingStartingPosition) {
      return;
    }

    var targetX = _xPixelsToMeters(
      details.localPosition.dx.clamp(
        0,
        widget.fieldImage.defaultSize.width * PathPainter.scale,
      ),
    );
    var targetY = _yPixelsToMeters(
      details.localPosition.dy.clamp(
        0,
        widget.fieldImage.defaultSize.height * PathPainter.scale,
      ),
    );
    final snapSetting =
        widget.prefs.getBool(PrefsKeys.snapToGuidelines) ??
        Defaults.snapToGuidelines;
    final ctrlHeld =
        HardwareKeyboard.instance.logicalKeysPressed.contains(
          LogicalKeyboardKey.controlLeft,
        ) ||
        HardwareKeyboard.instance.logicalKeysPressed.contains(
          LogicalKeyboardKey.controlRight,
        );
    if (snapSetting ^ ctrlHeld) {
      final waypointPositions = widget.allPaths
          .expand((path) => path.nodes)
          .map((node) => node.waypoint.position);
      num? closestX;
      num? closestY;
      for (final position in waypointPositions) {
        if (closestX == null ||
            (targetX - position.x).abs() < (targetX - closestX).abs()) {
          closestX = position.x;
        }
        if (closestY == null ||
            (targetY - position.y).abs() < (targetY - closestY).abs()) {
          closestY = position.y;
        }
      }
      if (closestX != null && (targetX - closestX).abs() < 0.1) {
        targetX = closestX.toDouble();
      }
      if (closestY != null && (targetY - closestY).abs() < 0.1) {
        targetY = closestY.toDouble();
      }
    }

    final pose = widget.auto.startingPose;
    setState(() {
      widget.auto.startingPose = Pose2d(
        Translation2d(targetX, targetY),
        pose.rotation,
      );
    });
  }

  void _finishStartingPoseDrag() {
    _panDownPosition = null;
    final before = _startingPoseBeforeDrag;
    if (before == null ||
        (!_draggingStartingPosition && !_draggingStartingRotation)) {
      _clearStartingPoseDrag();
      return;
    }
    final after = widget.auto.startingPose;
    _clearStartingPoseDrag();
    if (_samePose(before.pose, after)) {
      return;
    }

    widget.undoStack.add(
      Change<_StartingPoseSnapshot>(
        before,
        () {
          setState(() => widget.auto.setStartingPose(after));
          _onAutoChanged();
        },
        (oldValue) {
          setState(() {
            widget.auto.startingPose = oldValue.pose;
            widget.auto.startingPoseInitialized = oldValue.initialized;
          });
          _onAutoChanged();
        },
      ),
    );
  }

  void _clearStartingPoseDrag() {
    _draggingStartingPosition = false;
    _draggingStartingRotation = false;
    _startingPoseBeforeDrag = null;
  }

  Translation2d _startingRotationHandlePosition(Pose2d pose) {
    return pose.translation +
        Translation2d(
          _robotSize.height / 2 + _bumperOffset.x,
          _bumperOffset.y,
        ).rotateBy(pose.rotation);
  }

  double _xPixelsToMeters(double pixels) {
    return PathPainterUtil.xPixelsToMeters(
      pixels,
      PathPainter.scale,
      widget.fieldImage,
    );
  }

  double _yPixelsToMeters(double pixels) {
    return PathPainterUtil.yPixelsToMeters(
      pixels,
      PathPainter.scale,
      widget.fieldImage,
    );
  }

  double _pixelsToMeters(double pixels) =>
      (pixels / PathPainter.scale) / widget.fieldImage.pixelsPerMeter;

  static bool _samePose(Pose2d first, Pose2d second) {
    return first.translation == second.translation &&
        first.rotation == second.rotation;
  }
}

class _StartingPoseSnapshot {
  final Pose2d pose;
  final bool initialized;

  const _StartingPoseSnapshot(this.pose, this.initialized);
}
