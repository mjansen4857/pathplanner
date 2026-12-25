import 'package:pathplanner/widgets/editor/split_field_clipper.dart';
import 'package:pathplanner/path/waypoint_constraints.dart';

import 'dart:math';

import 'package:pathplanner/widgets/editor/graph_editor/path_branch_event_chips.dart';

import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/widgets/editor/graph_editor/graph_pane.dart';
import 'package:flutter/services.dart';
import 'package:flutter/gestures.dart';
import 'package:multi_split_view/multi_split_view.dart';
import 'package:pathplanner/path/graph.dart';
import 'package:pathplanner/path/path.dart' as path_model;
import 'package:pathplanner/path/simulation/path_simulator.dart';
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/path/waypoint.dart';
import 'package:pathplanner/services/project_condition_registry.dart';
import 'package:pathplanner/config/robot_config.dart';
import 'package:pathplanner/util/path_painter_util.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/editor/graph_editor/path_graph_node_card.dart';
import 'package:pathplanner/widgets/editor/graph_editor/visual_graph_editor.dart';
import 'package:pathplanner/widgets/editor/path_painter.dart';
import 'package:pathplanner/widgets/editor/preview_seekbar.dart';
import 'package:pathplanner/widgets/editor/simulation_export_button.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';
import 'package:undo/undo.dart';

class SplitPathEditor extends StatefulWidget {
  final SharedPreferences prefs;
  final path_model.Path path;
  final FieldImage fieldImage;
  final ChangeStack undoStack;
  final VoidCallback? onPathChanged;
  final Future<PathSimulationOutcome> Function(
    path_model.Path path,
    RobotConfig robotConfig,
  )?
  simulatePath;

  const SplitPathEditor({
    super.key,
    required this.prefs,
    required this.path,
    required this.fieldImage,
    required this.undoStack,
    this.onPathChanged,
    this.simulatePath,
  });

  @override
  State<SplitPathEditor> createState() => _SplitPathEditorState();
}

class _SplitPathEditorState extends State<SplitPathEditor>
    with TickerProviderStateMixin {
  final MultiSplitViewController _splitController = MultiSplitViewController();
  final VisualGraphController _graphController = VisualGraphController();

  late final AnimationController _previewController;
  late bool _graphOnRight;
  late final Size _robotSize;
  late final Translation2d _bumperOffset;
  PathGraphSimulationResult? _simulation;
  bool _isSimulating = true;
  bool _previewPaused = false;
  int _simulationGeneration = 0;

  String? _hoveredNodeId;
  String? _selectedNodeId;
  String? _draggedNodeId;
  String? _draggedTargetNodeId;
  String? _draggedRotationNodeId;
  path_model.PathGraphSnapshot? _fieldDragBefore;
  Waypoint? _dragOldWaypoint;
  Translation2d? _dragOldTarget;
  Rotation2d? _dragOldRotation;
  Offset? _panDownPosition;
  Offset? _doubleTapPosition;

  Set<String>? get _visibleFieldNodeIds => _hoveredNodeId == null
      ? null
      : widget.path.reverseReachableNodeIds(_hoveredNodeId!);

  bool _isNodeVisibleOnField(String nodeId) =>
      _visibleFieldNodeIds?.contains(nodeId) ?? true;

  @override
  void initState() {
    super.initState();
    _previewController = AnimationController(vsync: this, value: 0);
    _graphOnRight =
        widget.prefs.getBool(PrefsKeys.treeOnRight) ?? Defaults.treeOnRight;
    _robotSize = Size(
      widget.prefs.getDouble(PrefsKeys.robotWidth) ?? Defaults.robotWidth,
      widget.prefs.getDouble(PrefsKeys.robotLength) ?? Defaults.robotLength,
    );
    _bumperOffset = Translation2d(
      widget.prefs.getDouble(PrefsKeys.bumperOffsetX) ?? Defaults.bumperOffsetX,
      widget.prefs.getDouble(PrefsKeys.bumperOffsetY) ?? Defaults.bumperOffsetY,
    );

    final graphWeight =
        widget.prefs.getDouble(PrefsKeys.editorTreeWeight) ??
        Defaults.editorTreeWeight;
    _splitController.areas = [
      Area(flex: _graphOnRight ? 1 - graphWeight : graphWeight, min: 0.35),
      Area(flex: _graphOnRight ? graphWeight : 1 - graphWeight, min: 0.35),
    ];
    if (_applyDefaultConstraints()) widget.path.saveFile();
    WidgetsBinding.instance.addPostFrameCallback((_) => _simulatePath());
  }

  @override
  void didUpdateWidget(covariant SplitPathEditor oldWidget) {
    super.didUpdateWidget(oldWidget);
    if (!identical(widget.path, oldWidget.path)) {
      _simulation = null;
      _simulatePath();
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
    final field = _buildFieldPane(colorScheme);
    final graph = _buildGraphPane(colorScheme);

    final seekbar = PreviewSeekbar(
      previewController: _previewController,
      onPauseStateChanged: (paused) => _previewPaused = paused,
      totalPathTime: _simulation?.totalTimeSeconds ?? 0,
      enabled: _simulation != null,
    );

    return Stack(
      children: [
        Positioned.fill(
          child: ClipRect(
            clipper: SplitFieldClipper(
              controller: _splitController,
              fieldOnRight: !_graphOnRight,
            ),
            child: field,
          ),
        ),
        MultiSplitViewTheme(
          data: GraphPane.splitTheme(colorScheme),
          child: MultiSplitView(
            axis: Axis.horizontal,
            controller: _splitController,
            onDividerDragUpdate: (_) => _saveGraphWeight(),
            builder: (context, area) => (_graphOnRight
                ? [seekbar, graph]
                : [graph, seekbar])[area.index],
          ),
        ),
      ],
    );
  }

  Widget _buildFieldPane(ColorScheme colorScheme) {
    final visibleNodeIds = _visibleFieldNodeIds;
    return InteractiveViewer(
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
              key: const ValueKey('pathFieldGesture'),
              supportedDevices: const {
                PointerDeviceKind.mouse,
                PointerDeviceKind.touch,
                PointerDeviceKind.stylus,
                PointerDeviceKind.invertedStylus,
              },
              behavior: HitTestBehavior.opaque,
              onTapDown: _handleFieldTapDown,
              onDoubleTapDown: (details) =>
                  _doubleTapPosition = details.localPosition,
              onDoubleTap: _addFieldWaypoint,
              onDoubleTapCancel: () => _doubleTapPosition = null,
              onPanDown: (details) => _panDownPosition = details.localPosition,
              onPanStart: _handleFieldPanStart,
              onPanUpdate: _handleFieldPanUpdate,
              onPanEnd: (_) => _finishFieldDrag(),
              onPanCancel: _cancelFieldDrag,
              child: Stack(
                children: [
                  widget.fieldImage.getWidget(),
                  Positioned.fill(
                    child: CustomPaint(
                      painter: PathPainter(
                        colorScheme: colorScheme,
                        paintPaths: [
                          PaintPath(
                            path: widget.path,
                            visibleNodeIds: visibleNodeIds,
                          ),
                        ],
                        fieldImage: widget.fieldImage,
                        prefs: widget.prefs,
                        hoveredNodeId: _hoveredNodeId,
                        selectedNodeId: _selectedNodeId,
                        simulations: _simulation?.traversals ?? const [],
                        animation: _previewController.view,
                        simulationDurationSeconds:
                            _simulation?.totalTimeSeconds ?? 0,
                      ),
                    ),
                  ),
                ],
              ),
            ),
          ),
        ),
      ),
    );
  }

  Widget _buildGraphPane(ColorScheme colorScheme) {
    final diagnostics = widget.path.diagnostics;
    final selectedNode = _selectedNodeId == null
        ? null
        : widget.path.nodeById(_selectedNodeId!);
    return GraphPane(
      child: Column(
        children: [
          GraphToolbar(
            actions: (width) => [
              PopupMenuButton<WaypointType>(
                key: const ValueKey('addPathNodeButton'),
                tooltip: 'Add Waypoint',
                position: PopupMenuPosition.under,
                borderRadius: BorderRadius.circular(9),
                onSelected: _addToolbarNode,
                itemBuilder: (context) => const [
                  PopupMenuItem(
                    value: WaypointType.pose,
                    child: ListTile(
                      leading: Icon(Icons.explore_outlined),
                      title: Text('Pose waypoint'),
                      contentPadding: EdgeInsets.zero,
                    ),
                  ),
                  PopupMenuItem(
                    value: WaypointType.translation,
                    child: ListTile(
                      leading: Icon(Icons.location_on_outlined),
                      title: Text('Translation waypoint'),
                      contentPadding: EdgeInsets.zero,
                    ),
                  ),
                  PopupMenuItem(
                    value: WaypointType.pointTowards,
                    child: ListTile(
                      leading: Icon(Icons.gps_fixed_rounded),
                      title: Text('Point towards waypoint'),
                      contentPadding: EdgeInsets.zero,
                    ),
                  ),
                ],
                child: Ink(
                  height: 36,
                  padding: const EdgeInsets.symmetric(horizontal: 12),
                  decoration: BoxDecoration(
                    color: colorScheme.primary,
                    borderRadius: BorderRadius.circular(9),
                  ),
                  child: Row(
                    mainAxisSize: MainAxisSize.min,
                    children: [
                      Icon(
                        Icons.add_location_alt_outlined,
                        size: 20,
                        color: colorScheme.onPrimary,
                      ),
                      if (width >= 180) ...[
                        const SizedBox(width: 8),
                        Flexible(
                          child: Text(
                            'Add Waypoint',
                            maxLines: 1,
                            overflow: TextOverflow.ellipsis,
                            style: TextStyle(
                              color: colorScheme.onPrimary,
                              fontWeight: FontWeight.w600,
                            ),
                          ),
                        ),
                        const SizedBox(width: 6),
                        Icon(
                          Icons.expand_more_rounded,
                          size: 18,
                          color: colorScheme.onPrimary,
                        ),
                      ],
                    ],
                  ),
                ),
              ),
            ],
            diagnostics: _buildDiagnostics(diagnostics, colorScheme),
            exportButton: SimulationExportButton(
              name: widget.path.name,
              fieldImage: widget.fieldImage,
              routes: _simulation?.traversals ?? const [],
              prefs: widget.prefs,
              isSimulating: _isSimulating,
            ),
            onSideSwapped: _swapGraphSide,
          ),
          Expanded(
            child: LayoutBuilder(
              builder: (context, constraints) => Stack(
                children: [
                  Positioned.fill(
                    child: VisualGraphEditor(
                      controller: _graphController,
                      fitToContentOnInitialLayout: true,
                      contentPadding: const EdgeInsets.all(44),
                      nodes: [
                        for (final node in widget.path.nodes)
                          VisualGraphNode(
                            id: node.id,
                            position: node.editorPosition,
                            size: _nodeCardSize(node),
                            child: PathGraphNodeCard(
                              path: widget.path,
                              node: node,
                              selected: node.id == _selectedNodeId,
                              onDelete: _deleteNode,
                              onEdit: _editNode,
                              onHovered: (id) {
                                if (_hoveredNodeId != id) {
                                  setState(() => _hoveredNodeId = id);
                                }
                              },
                              onSelected: (id) {
                                if (_selectedNodeId != id) {
                                  setState(() => _selectedNodeId = id);
                                }
                              },
                              routeTimes:
                                  _simulation?.routeTimesByLeafNodeId[node
                                      .id] ??
                                  const [],
                            ),
                          ),
                      ],
                      branches: [
                        for (final branch in widget.path.branches)
                          VisualGraphBranch(
                            id: branch.id,
                            sourceId: branch.sourceId,
                            targetId: branch.targetId,
                            customBadge: true,
                            badgeSize: PathBranchEventChips.sizeFor(
                              branch.events.length,
                            ),
                            badge: PathBranchEventChips(
                              key: ValueKey('branchEvents-${branch.id}'),
                              branch: branch,
                              transitionBadge: _transitionBadge(
                                branch.transition,
                              ),
                              onEditTransition: () => _editBranch(branch.id),
                              status: _branchEventStatus(branch),
                              onAdd: (name) => _editBranchEvents(
                                branch.id,
                                (events) => events.add(
                                  path_model.BranchEvent(name: name),
                                ),
                              ),
                              onRemove: (index) {
                                _editBranchEvents(
                                  branch.id,
                                  (events) => events.removeAt(index),
                                );
                              },
                              onPositionChanged: (index, position) =>
                                  _editBranchEvents(
                                    branch.id,
                                    (events) =>
                                        events[index] = path_model.BranchEvent(
                                          name: events[index].name,
                                          position: position,
                                        ),
                                  ),
                            ),
                          ),
                      ],
                      onNodeMoved: (id, _, position) => _editNode(
                        id,
                        (node) => node.editorPosition = position,
                      ),
                      onConnect: _connectNodes,
                      onConnectToEmpty: _connectToNewNode,
                      onBranchTap: (id, _) => _editBranch(id),
                      onCanvasTap: () {
                        if (_selectedNodeId != null) {
                          setState(() => _selectedNodeId = null);
                        }
                      },
                    ),
                  ),
                  if (selectedNode != null)
                    Positioned(
                      right: 16,
                      bottom: 16,
                      width: min(370, constraints.maxWidth - 32),
                      child: ConstrainedBox(
                        constraints: BoxConstraints(
                          maxHeight: min(
                            540,
                            max(160, constraints.maxHeight - 32),
                          ),
                        ),
                        child: PathGraphNodeSettingsPanel(
                          defaultConstraints: WaypointConstraints.fromPrefs(
                            widget.prefs,
                          ),
                          path: widget.path,
                          node: selectedNode,
                          onEdit: _editNode,
                          onClose: () => setState(() => _selectedNodeId = null),
                        ),
                      ),
                    ),
                ],
              ),
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildDiagnostics(
    GraphDiagnostics diagnostics,
    ColorScheme colorScheme,
  ) {
    if (!diagnostics.hasWarnings && !diagnostics.hasHardErrors) {
      return const SizedBox.shrink();
    }
    final messages = [...diagnostics.hardErrors, ...diagnostics.warnings];
    return Tooltip(
      message: messages.join('\n'),
      child: Container(
        key: const ValueKey('pathGraphDiagnostics'),
        padding: const EdgeInsets.symmetric(horizontal: 8, vertical: 5),
        decoration: BoxDecoration(
          color: diagnostics.hasHardErrors
              ? colorScheme.errorContainer
              : Colors.amber.withAlpha(30),
          borderRadius: BorderRadius.circular(8),
        ),
        child: Row(
          mainAxisSize: MainAxisSize.min,
          children: [
            Icon(
              Icons.warning_amber_rounded,
              size: 17,
              color: diagnostics.hasHardErrors
                  ? colorScheme.error
                  : Colors.amber.shade300,
            ),
            const SizedBox(width: 5),
            Flexible(
              child: Text(
                messages.first,
                maxLines: 1,
                overflow: TextOverflow.ellipsis,
                style: const TextStyle(fontSize: 12),
              ),
            ),
          ],
        ),
      ),
    );
  }

  Widget _transitionBadge(PathTransition transition) {
    return switch (transition) {
      DistanceTransition(:final distanceMeters) => Row(
        key: const ValueKey('distanceTransitionBadge'),
        mainAxisSize: MainAxisSize.min,
        children: [
          const Icon(Icons.straighten_rounded, size: 16),
          const SizedBox(width: 5),
          Flexible(
            child: Text(
              '${distanceMeters.toStringAsFixed(2)} m',
              maxLines: 1,
              overflow: TextOverflow.ellipsis,
            ),
          ),
        ],
      ),
      ConditionTransition(:final conditionName) => Row(
        key: const ValueKey('conditionTransitionBadge'),
        mainAxisSize: MainAxisSize.min,
        children: [
          Icon(
            Icons.question_mark_rounded,
            size: 16,
            color: conditionName?.trim().isNotEmpty == true
                ? null
                : Theme.of(context).colorScheme.error,
          ),
          const SizedBox(width: 3),
          Flexible(
            child: Text(
              conditionName?.trim().isNotEmpty ?? false
                  ? conditionName!
                  : 'Unset',
              overflow: TextOverflow.ellipsis,
            ),
          ),
        ],
      ),
    };
  }

  void _addToolbarNode(WaypointType kind) {
    final graphCenter =
        _graphController.viewportCenterInScene ?? const Offset(300, 250);
    final node = path_model.PathNode(
      waypoint: _newWaypoint(kind, const Translation2d()),
      editorPosition: Offset.zero,
    );
    const cardSize = PathGraphNodeCard.cardSize;
    node.editorPosition =
        graphCenter - Offset(cardSize.width / 2, cardSize.height / 2);
    _commitGraphMutation(() => widget.path.addNode(node));
    setState(() => _selectedNodeId = node.id);
  }

  Future<void> _connectNodes(GraphConnectionRequest request) async {
    if (!widget.path.canAddBranch(request.sourceId, request.targetId)) {
      _showRejectedConnection();
      return;
    }
    final result = await showDialog<_PathTransitionDialogResult>(
      context: context,
      builder: (context) =>
          _PathTransitionDialog(initialTransition: DistanceTransition()),
    );
    if (!mounted || result == null) {
      return;
    }
    _commitGraphMutation(
      () => widget.path.addBranch(
        path_model.PathBranch(
          sourceId: request.sourceId,
          targetId: request.targetId,
          transition: result.transition,
        ),
      ),
    );
  }

  Future<void> _connectToNewNode(GraphEmptyConnectionRequest request) async {
    final existing = widget.path.nodeById(request.nodeId);
    if (existing == null) {
      return;
    }
    final result = await showDialog<_PathTransitionDialogResult>(
      context: context,
      builder: (context) => _PathTransitionDialog(
        initialTransition: DistanceTransition(),
        chooseWaypointKind: true,
      ),
    );
    if (!mounted || result == null) {
      return;
    }

    final position = _offsetWaypointPosition(existing.waypoint.position);
    final kind = result.waypointKind ?? WaypointType.translation;
    final waypoint = _newWaypoint(kind, position);
    const newNodeSize = PathGraphNodeCard.cardSize;
    final cardOffset = request.existingNodeIsSource
        ? Offset(newNodeSize.width / 2, 0)
        : Offset(newNodeSize.width / 2, newNodeSize.height);
    final node = path_model.PathNode(
      waypoint: waypoint,
      editorPosition: request.scenePosition - cardOffset,
    );
    final branch = path_model.PathBranch(
      sourceId: request.existingNodeIsSource ? existing.id : node.id,
      targetId: request.existingNodeIsSource ? node.id : existing.id,
      transition: result.transition,
    );
    _commitGraphMutation(() {
      if (!widget.path.addNode(node)) {
        return false;
      }
      if (!widget.path.addBranch(branch)) {
        widget.path.removeNode(node.id);
        return false;
      }
      return true;
    });
    setState(() => _selectedNodeId = node.id);
  }

  void _editBranchEvents(
    String branchId,
    void Function(List<path_model.BranchEvent>) edit,
  ) {
    _commitGraphMutation(() {
      final branch = _branchById(branchId);
      if (branch == null) return false;
      edit(branch.events);
      return true;
    });
  }

  Map<int, String> _branchEventStatus(path_model.PathBranch branch) {
    final simulation = _simulation;
    if (simulation == null) return {};
    final status = <int, String>{};
    for (var index = 0; index < branch.events.length; index++) {
      final unreached = <String>[];
      for (
        var traversalIndex = 0;
        traversalIndex < simulation.simulatedTraversals.length;
        traversalIndex++
      ) {
        final traversal = simulation.simulatedTraversals[traversalIndex];
        if (!traversal.path.branchIds.contains(branch.id)) continue;
        if (!traversal.simulation.branchEventMarkers.any(
          (marker) =>
              marker.branchId == branch.id && marker.eventIndex == index,
        )) {
          unreached.add('Traversal ${traversalIndex + 1}');
        }
      }
      if (unreached.isNotEmpty) {
        final source = widget.path.nodeById(branch.sourceId)!.waypoint.position;
        final target = widget.path.nodeById(branch.targetId)!.waypoint.position;
        status[index] =
            'Unreached: ${unreached.join(', ')}${source.getDistance(target) == 0 ? ' (waypoints coincide; distance ratio is undefined)' : ''}';
      }
    }
    return status;
  }

  Future<void> _editBranch(String branchId) async {
    final branch = _branchById(branchId);
    if (branch == null) {
      return;
    }
    final result = await showDialog<_PathTransitionDialogResult>(
      context: context,
      builder: (context) => _PathTransitionDialog(
        initialTransition: branch.transition,
        allowDelete: true,
      ),
    );
    if (!mounted || result == null) {
      return;
    }
    if (result.delete) {
      _commitGraphMutation(() => widget.path.removeBranch(branchId));
      return;
    }
    _commitGraphMutation(() {
      final current = _branchById(branchId);
      if (current == null) {
        return false;
      }
      current.transition = result.transition;
      if (result.transition case ConditionTransition(:final conditionName)) {
        ProjectConditionRegistry.register(conditionName);
      }
      return true;
    });
  }

  path_model.PathBranch? _branchById(String id) {
    for (final branch in widget.path.branches) {
      if (branch.id == id) {
        return branch;
      }
    }
    return null;
  }

  void _editNode(String nodeId, void Function(path_model.PathNode node) edit) {
    _commitGraphMutation(() {
      final node = widget.path.nodeById(nodeId);
      if (node == null) {
        return false;
      }
      edit(node);
      return true;
    });
  }

  void _deleteNode(String nodeId) {
    _commitGraphMutation(() => widget.path.removeNode(nodeId));
    if (_selectedNodeId == nodeId || _hoveredNodeId == nodeId) {
      setState(() {
        if (_selectedNodeId == nodeId) {
          _selectedNodeId = null;
        }
        if (_hoveredNodeId == nodeId) {
          _hoveredNodeId = null;
        }
      });
    }
  }

  Size _nodeCardSize(path_model.PathNode node) => PathGraphNodeCard.sizeFor(
    widget.path,
    node,
    textScaler: MediaQuery.textScalerOf(context),
    routeCount: _simulation?.routeTimesByLeafNodeId[node.id]?.length ?? 0,
  );

  void _addFieldWaypoint() {
    final position = _doubleTapPosition;
    _doubleTapPosition = null;
    _panDownPosition = null;
    if (position == null) return;
    FocusManager.instance.primaryFocus?.unfocus();

    // Capture the ends before adding the new node, which is itself a leaf.
    final ends = widget.path.leafNodes;
    final parent = ends.length == 1 ? ends.single : null;
    final node = path_model.PathNode(
      waypoint: PoseWaypoint(
        position: _clampedFieldPosition(position),
        rotation: const Rotation2d(),
      ),
      editorPosition: Offset.zero,
    );
    final size = _nodeCardSize(node);
    node.editorPosition = parent == null
        ? (_graphController.viewportCenterInScene ?? const Offset(300, 250)) -
              Offset(size.width / 2, size.height / 2)
        : parent.editorPosition + Offset(0, _nodeCardSize(parent).height + 120);
    while (widget.path.nodes.any(
      (existing) => (existing.editorPosition & _nodeCardSize(existing))
          .inflate(16)
          .overlaps(node.editorPosition & size),
    )) {
      node.editorPosition += Offset(size.width + 40, 0);
    }
    _commitGraphMutation(() {
      if (!widget.path.addNode(node)) return false;
      return parent == null ||
          widget.path.addBranch(
            path_model.PathBranch(sourceId: parent.id, targetId: node.id),
          );
    });
    setState(() {
      _selectedNodeId = node.id;
      _hoveredNodeId = null;
    });
    WidgetsBinding.instance.addPostFrameCallback((_) {
      if (mounted) _graphController.centerNode(node.id);
    });
  }

  void _handleFieldTapDown(TapDownDetails details) {
    FocusManager.instance.primaryFocus?.unfocus();
    final point = Translation2d(
      _xPixelsToMeters(details.localPosition.dx),
      _yPixelsToMeters(details.localPosition.dy),
    );
    if (_pointTowardsTargetHitTest(point.x, point.y) != null) {
      return;
    }
    final hitRadius = _pixelsToMeters(
      PathPainterUtil.uiPointSizeToPixels(
        25,
        PathPainter.scale,
        widget.fieldImage,
      ),
    );
    for (final node in widget.path.nodes.reversed) {
      if (!_isNodeVisibleOnField(node.id)) {
        continue;
      }
      if (node.waypoint.isPointInAnchor(point.x, point.y, hitRadius)) {
        setState(() => _selectedNodeId = node.id);
        _graphController.centerNode(node.id);
        return;
      }
    }
    final rotationNodeId = _rotationHandleHitTest(point.x, point.y);
    if (rotationNodeId != null) {
      setState(() => _selectedNodeId = rotationNodeId);
      _graphController.centerNode(rotationNodeId);
      return;
    }
    setState(() => _selectedNodeId = null);
  }

  void _handleFieldPanStart(DragStartDetails details) {
    final startPosition = _panDownPosition ?? details.localPosition;
    _panDownPosition = null;
    final x = _xPixelsToMeters(startPosition.dx);
    final y = _yPixelsToMeters(startPosition.dy);
    final targetNodeId = _pointTowardsTargetHitTest(x, y);
    if (targetNodeId != null) {
      final waypoint = widget.path.nodeById(targetNodeId)?.waypoint;
      if (waypoint is PointTowardsWaypoint) {
        _fieldDragBefore = widget.path.snapshotGraph();
        _draggedTargetNodeId = targetNodeId;
        _dragOldTarget = waypoint.targetPosition;
        setState(() {
          widget.path.updatePointTowardsTarget(
            targetNodeId,
            _clampedFieldPosition(details.localPosition),
          );
        });
        return;
      }
    }
    final hitRadius = _pixelsToMeters(
      PathPainterUtil.uiPointSizeToPixels(
        25,
        PathPainter.scale,
        widget.fieldImage,
      ),
    );

    for (final node in widget.path.nodes.reversed) {
      if (!_isNodeVisibleOnField(node.id)) {
        continue;
      }
      if (node.waypoint.startDragging(x, y, hitRadius)) {
        _fieldDragBefore = widget.path.snapshotGraph();
        _draggedNodeId = node.id;
        _dragOldWaypoint = node.waypoint.clone();
        setState(() => _selectedNodeId = node.id);
        return;
      }
    }

    final rotationId = _rotationHandleHitTest(x, y);
    final rotationNode = rotationId == null
        ? null
        : widget.path.nodeById(rotationId)?.waypoint;
    if (rotationNode is PoseWaypoint) {
      _fieldDragBefore = widget.path.snapshotGraph();
      _draggedRotationNodeId = rotationId;
      _dragOldRotation = rotationNode.rotation;
      setState(() => _selectedNodeId = rotationId);
    }
  }

  void _handleFieldPanUpdate(DragUpdateDetails details) {
    final draggedTargetNodeId = _draggedTargetNodeId;
    if (draggedTargetNodeId != null) {
      final target = _clampedFieldPosition(details.localPosition);
      setState(() {
        widget.path.updatePointTowardsTarget(draggedTargetNodeId, target);
      });
      return;
    }

    final draggedNodeId = _draggedNodeId;
    if (draggedNodeId != null) {
      final dragged = widget.path.nodeById(draggedNodeId)?.waypoint;
      if (dragged == null) {
        return;
      }
      final target = _clampedFieldPosition(details.localPosition);
      num targetX = target.x;
      num targetY = target.y;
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
        num? closestX;
        num? closestY;
        for (final node in widget.path.nodes) {
          final waypoint = node.waypoint;
          if (node.id == draggedNodeId || !_isNodeVisibleOnField(node.id)) {
            continue;
          }
          if (closestX == null ||
              (targetX - waypoint.position.x).abs() <
                  (targetX - closestX).abs()) {
            closestX = waypoint.position.x;
          }
          if (closestY == null ||
              (targetY - waypoint.position.y).abs() <
                  (targetY - closestY).abs()) {
            closestY = waypoint.position.y;
          }
        }
        if (closestX != null && (targetX - closestX).abs() < 0.1) {
          targetX = closestX;
        }
        if (closestY != null && (targetY - closestY).abs() < 0.1) {
          targetY = closestY;
        }
      }
      setState(() => dragged.dragUpdate(targetX, targetY));
      return;
    }

    final rotationId = _draggedRotationNodeId;
    final waypoint = rotationId == null
        ? null
        : widget.path.nodeById(rotationId)?.waypoint;
    if (waypoint is PoseWaypoint) {
      final x = _xPixelsToMeters(details.localPosition.dx);
      final y = _yPixelsToMeters(details.localPosition.dy);
      setState(() {
        waypoint.rotation = Rotation2d.fromComponents(
          x - waypoint.position.x,
          y - waypoint.position.y,
        );
      });
    }
  }

  void _finishFieldDrag() {
    _panDownPosition = null;
    final targetNodeId = _draggedTargetNodeId;
    if (targetNodeId != null) {
      final waypoint = widget.path.nodeById(targetNodeId)?.waypoint;
      final changed =
          waypoint is PointTowardsWaypoint &&
          waypoint.targetPosition != _dragOldTarget;
      _draggedTargetNodeId = null;
      _dragOldTarget = null;
      _finishTransientGraphEdit(changed);
      return;
    }

    final draggedId = _draggedNodeId;
    if (draggedId != null) {
      final waypoint = widget.path.nodeById(draggedId)?.waypoint;
      waypoint?.stopDragging();
      final changed = waypoint != null && waypoint != _dragOldWaypoint;
      _draggedNodeId = null;
      _dragOldWaypoint = null;
      _finishTransientGraphEdit(changed);
      return;
    }

    final rotationId = _draggedRotationNodeId;
    if (rotationId != null) {
      final waypoint = widget.path.nodeById(rotationId)?.waypoint;
      final changed =
          waypoint is PoseWaypoint && waypoint.rotation != _dragOldRotation;
      _draggedRotationNodeId = null;
      _dragOldRotation = null;
      _finishTransientGraphEdit(changed);
    }
  }

  void _cancelFieldDrag() {
    final before = _fieldDragBefore;
    _draggedNodeId = null;
    _draggedTargetNodeId = null;
    _draggedRotationNodeId = null;
    _dragOldWaypoint = null;
    _dragOldTarget = null;
    _dragOldRotation = null;
    _fieldDragBefore = null;
    if (before != null) {
      setState(() => widget.path.restoreGraph(before));
    }
  }

  void _finishTransientGraphEdit(bool changed) {
    final before = _fieldDragBefore;
    _fieldDragBefore = null;
    if (before == null || !changed) {
      return;
    }
    final after = widget.path.snapshotGraph();
    widget.path.restoreGraph(before);
    _pushSnapshotChange(before, after);
  }

  String? _rotationHandleHitTest(num x, num y) {
    final hitRadius = _pixelsToMeters(
      PathPainterUtil.uiPointSizeToPixels(
        15,
        PathPainter.scale,
        widget.fieldImage,
      ),
    );
    final pointer = Translation2d(x, y);
    for (final node in widget.path.nodes.reversed) {
      if (!_isNodeVisibleOnField(node.id)) {
        continue;
      }
      final waypoint = node.waypoint;
      if (waypoint is PoseWaypoint &&
          _rotationHandlePosition(waypoint).getDistance(pointer) < hitRadius) {
        return node.id;
      }
    }
    return null;
  }

  String? _pointTowardsTargetHitTest(num x, num y) {
    final selectedNodeId = _selectedNodeId;
    if (selectedNodeId == null || !_isNodeVisibleOnField(selectedNodeId)) {
      return null;
    }
    final waypoint = widget.path.nodeById(selectedNodeId)?.waypoint;
    if (waypoint is! PointTowardsWaypoint) {
      return null;
    }
    final hitRadius = _pixelsToMeters(
      PathPainterUtil.uiPointSizeToPixels(
        40,
        PathPainter.scale,
        widget.fieldImage,
      ),
    );
    final pointer = Translation2d(x, y);
    return waypoint.targetPosition.getDistance(pointer) < hitRadius
        ? selectedNodeId
        : null;
  }

  Translation2d _rotationHandlePosition(PoseWaypoint waypoint) {
    final handleOffset = Translation2d(
      (_robotSize.height / 2) + _bumperOffset.x,
      _bumperOffset.y,
    ).rotateBy(waypoint.rotation);
    return waypoint.position + handleOffset;
  }

  Translation2d _clampedFieldPosition(Offset localPosition) {
    final size = widget.fieldImage.getFieldSizeMeters();
    return Translation2d(
      _xPixelsToMeters(localPosition.dx).clamp(-size.width / 2, size.width / 2),
      _yPixelsToMeters(localPosition.dy)
          .clamp(-size.height / 2, size.height / 2),
    );
  }

  Translation2d _offsetWaypointPosition(Translation2d origin) {
    final size = widget.fieldImage.getFieldSizeMeters();
    var x = origin.x + 1;
    if (x > size.width / 2) {
      x = origin.x - 1;
    }
    return Translation2d(
      x.clamp(-size.width / 2, size.width / 2),
      origin.y.clamp(-size.height / 2, size.height / 2),
    );
  }

  Waypoint _newWaypoint(WaypointType kind, Translation2d position) {
    return switch (kind) {
      WaypointType.pose => PoseWaypoint(
        position: position,
        rotation: const Rotation2d(),
      ),
      WaypointType.translation => TranslationWaypoint(position: position),
      WaypointType.pointTowards => PointTowardsWaypoint(position: position),
    };
  }

  void _showRejectedConnection() {
    ScaffoldMessenger.of(context)
      ..hideCurrentSnackBar()
      ..showSnackBar(
        const SnackBar(
          content: Text('That branch would create a cycle.'),
          behavior: SnackBarBehavior.floating,
        ),
      );
  }

  void _commitGraphMutation(bool Function() mutation) {
    final before = widget.path.snapshotGraph();
    if (!mutation()) {
      widget.path.restoreGraph(before);
      return;
    }
    widget.path.synchronizeInheritedTargets();
    final after = widget.path.snapshotGraph();
    widget.path.restoreGraph(before);
    _pushSnapshotChange(before, after);
  }

  void _pushSnapshotChange(
    path_model.PathGraphSnapshot before,
    path_model.PathGraphSnapshot after,
  ) {
    widget.undoStack.add(
      Change<path_model.PathGraphSnapshot>(
        before,
        () => _restoreGraph(after),
        _restoreGraph,
      ),
    );
  }

  void _restoreGraph(path_model.PathGraphSnapshot snapshot) {
    setState(() {
      widget.path.restoreGraph(snapshot);
      _saveAndNotify();
    });
  }

  bool _applyDefaultConstraints() {
    final defaults = WaypointConstraints.fromPrefs(widget.prefs);
    var changed = false;
    for (final node in widget.path.nodes) {
      changed = node.waypoint.applyDefaultConstraints(defaults) || changed;
    }
    return changed;
  }

  void _saveAndNotify() {
    _applyDefaultConstraints();
    widget.path.saveFile();
    widget.onPathChanged?.call();
    _simulatePath();
  }

  Future<void> _simulatePath() async {
    if (!mounted) return;
    if (!_isSimulating) setState(() => _isSimulating = true);
    final generation = ++_simulationGeneration;
    final previous = _simulation;
    final previousTime = previous == null
        ? 0.0
        : _previewController.value * previous.totalTimeSeconds;
    late final PathSimulationOutcome outcome;
    try {
      outcome =
          await (widget.simulatePath ?? PathSimulator.simulatePathInBackground)(
            widget.path,
            RobotConfig.fromPrefs(widget.prefs),
          );
    } catch (error) {
      outcome = PathSimulationOutcome.failed(
        PathSimulationFailure(
          PathSimulationFailureKind.invalidConfiguration,
          error.toString(),
        ),
      );
    }
    if (!mounted || generation != _simulationGeneration) {
      return;
    }

    final result = outcome.result;
    setState(() {
      _isSimulating = false;
      _simulation = result;
    });
    if (result == null) {
      _previewController
        ..stop()
        ..reset();
      return;
    }

    _previewController
      ..stop()
      ..duration = Duration(
        milliseconds: max(1, (result.totalTimeSeconds * 1000).round()),
      );
    if (_previewPaused) {
      _previewController.value = result.totalTimeSeconds <= 0
          ? 0
          : (previousTime / result.totalTimeSeconds).clamp(0.0, 1.0).toDouble();
    } else {
      _previewController
        ..value = 0
        ..repeat();
    }
  }

  void _swapGraphSide() {
    setState(() {
      _graphOnRight = !_graphOnRight;
      widget.prefs.setBool(PrefsKeys.treeOnRight, _graphOnRight);
      _splitController.areas = _splitController.areas.reversed.toList();
    });
  }

  void _saveGraphWeight() {
    final weight = _graphOnRight
        ? _splitController.areas[1].flex
        : _splitController.areas[0].flex;
    widget.prefs.setDouble(PrefsKeys.editorTreeWeight, weight ?? 0.5);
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
}

class _PathTransitionDialogResult {
  final PathTransition transition;
  final WaypointType? waypointKind;
  final bool delete;

  const _PathTransitionDialogResult({
    required this.transition,
    this.waypointKind,
    this.delete = false,
  });
}

class _PathTransitionDialog extends StatefulWidget {
  final PathTransition initialTransition;
  final bool allowDelete;
  final bool chooseWaypointKind;

  const _PathTransitionDialog({
    required this.initialTransition,
    this.allowDelete = false,
    this.chooseWaypointKind = false,
  });

  @override
  State<_PathTransitionDialog> createState() => _PathTransitionDialogState();
}

class _PathTransitionDialogState extends State<_PathTransitionDialog> {
  late String _transitionType;
  late WaypointType _waypointKind;
  late final TextEditingController _distanceController;
  late final TextEditingController _conditionController;
  late final TextEditingController _previewDistanceController;
  late final FocusNode _conditionFocusNode;
  String? _distanceError;
  String? _previewDistanceError;

  @override
  void initState() {
    super.initState();
    _transitionType = widget.initialTransition is ConditionTransition
        ? 'condition'
        : 'distance';
    _waypointKind = WaypointType.translation;
    _distanceController = TextEditingController(
      text: widget.initialTransition is DistanceTransition
          ? (widget.initialTransition as DistanceTransition).distanceMeters
                .toString()
          : DistanceTransition.defaultDistanceMeters.toString(),
    );
    _conditionController = TextEditingController(
      text: widget.initialTransition is ConditionTransition
          ? (widget.initialTransition as ConditionTransition).conditionName ??
                ''
          : '',
    );
    _previewDistanceController = TextEditingController(
      text: widget.initialTransition is ConditionTransition
          ? (widget.initialTransition as ConditionTransition)
                .previewDistanceMeters
                .toString()
          : ConditionTransition.defaultPreviewDistanceMeters.toString(),
    );
    _conditionFocusNode = FocusNode();
  }

  @override
  void dispose() {
    _distanceController.dispose();
    _conditionController.dispose();
    _previewDistanceController.dispose();
    _conditionFocusNode.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    final theme = Theme.of(context);
    final colors = theme.colorScheme;
    return AlertDialog(
      title: Text(widget.allowDelete ? 'Edit Branch' : 'Create Branch'),
      titlePadding: const EdgeInsets.fromLTRB(20, 16, 20, 0),
      contentPadding: const EdgeInsets.symmetric(horizontal: 20, vertical: 14),
      scrollable: true,
      content: SizedBox(
        width: 420,
        child: Column(
          mainAxisSize: MainAxisSize.min,
          children: [
            if (widget.chooseWaypointKind) ...[
              DropdownButtonFormField<WaypointType>(
                key: const ValueKey('newConnectedWaypointType'),
                initialValue: _waypointKind,
                isExpanded: true,
                dropdownColor: theme.popupMenuTheme.color,
                borderRadius: BorderRadius.circular(10),
                decoration: const InputDecoration(
                  labelText: 'New waypoint type',
                  isDense: true,
                ),
                items: const [
                  DropdownMenuItem(
                    value: WaypointType.translation,
                    child: Text('Translation waypoint'),
                  ),
                  DropdownMenuItem(
                    value: WaypointType.pose,
                    child: Text('Pose waypoint'),
                  ),
                  DropdownMenuItem(
                    value: WaypointType.pointTowards,
                    child: Text('Point towards waypoint'),
                  ),
                ],
                onChanged: (value) {
                  if (value != null) {
                    setState(() => _waypointKind = value);
                  }
                },
              ),
              const SizedBox(height: 16),
            ],
            DropdownButtonFormField<String>(
              key: const ValueKey('pathTransitionType'),
              initialValue: _transitionType,
              isExpanded: true,
              dropdownColor: theme.popupMenuTheme.color,
              borderRadius: BorderRadius.circular(10),
              decoration: InputDecoration(
                labelText: 'Transition',
                isDense: true,
                prefixIcon: Icon(
                  _transitionType == 'distance'
                      ? Icons.straighten_rounded
                      : Icons.question_mark_rounded,
                  size: 18,
                ),
              ),
              items: const [
                DropdownMenuItem(value: 'distance', child: Text('Distance')),
                DropdownMenuItem(value: 'condition', child: Text('Condition')),
              ],
              onChanged: (value) {
                if (value != null) {
                  setState(() => _transitionType = value);
                }
              },
            ),
            const SizedBox(height: 16),
            if (_transitionType == 'distance')
              TextField(
                key: const ValueKey('pathTransitionDistance'),
                controller: _distanceController,
                autofocus: true,
                keyboardType: const TextInputType.numberWithOptions(
                  decimal: true,
                ),
                decoration: InputDecoration(
                  labelText: 'Distance (m)',
                  isDense: true,
                  errorText: _distanceError,
                ),
              )
            else ...[
              RawAutocomplete<String>(
                textEditingController: _conditionController,
                focusNode: _conditionFocusNode,
                optionsBuilder: (value) {
                  final query = value.text.trim().toLowerCase();
                  return ProjectConditionRegistry.conditions.where(
                    (condition) =>
                        query.isEmpty ||
                        condition.toLowerCase().contains(query),
                  );
                },
                onSelected: (value) => _conditionController.text = value,
                fieldViewBuilder:
                    (context, controller, focusNode, onSubmitted) {
                      return TextField(
                        key: const ValueKey('pathTransitionCondition'),
                        controller: controller,
                        focusNode: focusNode,
                        autofocus: true,
                        decoration: const InputDecoration(
                          labelText: 'Condition (select or create)',
                          isDense: true,
                        ),
                        onSubmitted: (_) => onSubmitted(),
                      );
                    },
                optionsViewBuilder: (context, onSelected, options) {
                  final highlighted = AutocompleteHighlightedOption.of(context);
                  return Align(
                    alignment: Alignment.topLeft,
                    child: Material(
                      color: theme.popupMenuTheme.color,
                      shape: theme.popupMenuTheme.shape,
                      clipBehavior: Clip.antiAlias,
                      elevation: 6,
                      child: ConstrainedBox(
                        constraints: const BoxConstraints(maxHeight: 200),
                        child: ListView(
                          padding: const EdgeInsets.symmetric(vertical: 4),
                          shrinkWrap: true,
                          children: [
                            for (final (index, option) in options.indexed)
                              ListTile(
                                dense: true,
                                selected: index == highlighted,
                                selectedTileColor: colors.primary.withAlpha(24),
                                title: Text(option),
                                onTap: () => onSelected(option),
                              ),
                          ],
                        ),
                      ),
                    ),
                  );
                },
              ),
              const SizedBox(height: 16),
              TextField(
                key: const ValueKey('pathConditionPreviewDistance'),
                controller: _previewDistanceController,
                keyboardType: const TextInputType.numberWithOptions(
                  decimal: true,
                ),
                decoration: InputDecoration(
                  labelText: 'Preview Distance (m)',
                  isDense: true,
                  helperText: 'Used as the handoff distance while previewing this branch',
                  helperMaxLines: 2,
                  errorText: _previewDistanceError,
                ),
              ),
            ],
          ],
        ),
      ),
      actions: [
        if (widget.allowDelete)
          TextButton.icon(
            key: const ValueKey('deletePathBranchButton'),
            style: TextButton.styleFrom(foregroundColor: colors.error),
            onPressed: () => Navigator.of(context).pop(
              _PathTransitionDialogResult(
                transition: widget.initialTransition.clone(),
                delete: true,
              ),
            ),
            icon: const Icon(Icons.delete_outline, size: 18),
            label: const Text('Delete'),
          ),
        TextButton(
          onPressed: () => Navigator.of(context).pop(),
          child: const Text('Cancel'),
        ),
        FilledButton(
          key: const ValueKey('savePathTransitionButton'),
          onPressed: _submit,
          child: const Text('Save'),
        ),
      ],
    );
  }

  void _submit() {
    late final PathTransition transition;
    if (_transitionType == 'distance') {
      final value = num.tryParse(_distanceController.text);
      if (value == null || !value.isFinite || value < 0) {
        setState(() => _distanceError = 'Enter a non-negative number');
        return;
      }
      transition = DistanceTransition(distanceMeters: value);
    } else {
      final value = _conditionController.text.trim();
      final previewDistance = num.tryParse(_previewDistanceController.text);
      if (previewDistance == null ||
          !previewDistance.isFinite ||
          previewDistance < 0) {
        setState(() => _previewDistanceError = 'Enter a non-negative number');
        return;
      }
      transition = ConditionTransition(
        conditionName: value.isEmpty ? null : value,
        previewDistanceMeters: previewDistance,
      );
      ProjectConditionRegistry.register(value);
    }
    Navigator.of(context).pop(
      _PathTransitionDialogResult(
        transition: transition,
        waypointKind: widget.chooseWaypointKind ? _waypointKind : null,
      ),
    );
  }
}
