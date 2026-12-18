import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/auto/auto_preview_selection.dart';
import 'package:pathplanner/widgets/editor/preview_route_color.dart';
import 'package:pathplanner/path/graph.dart';
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/auto/pathplanner_auto.dart';
import 'package:pathplanner/services/project_condition_registry.dart';
import 'package:pathplanner/widgets/editor/graph_editor/visual_graph_editor.dart';
import 'package:pathplanner/widgets/editor/graph_editor/graph_node_badges.dart';
import 'package:pathplanner/widgets/editor/tree_widgets/starting_pose_tree.dart';
import 'package:undo/undo.dart';
import 'package:pathplanner/widgets/editor/event_names_editor.dart';
import 'package:pathplanner/widgets/editor/graph_editor/path_branch_event_chips.dart';

/// Visual directed-graph editor for autos.
class AutoTree extends StatefulWidget {
  final PathPlannerAuto auto;
  final List<String> allPathNames;
  final Map<String, PathSimulationResult> choreoTrajectories;
  final Future<Map<String, PathSimulationResult>> Function()?
  onRefreshChoreoTrajectories;
  final ValueChanged<String?>? onNodeHovered;
  final Widget? exportButton;
  final VoidCallback? onSideSwapped;
  final VoidCallback? onAutoChanged;
  final ChangeStack undoStack;
  final ValueChanged<String?>? onEditPathPressed;
  final Set<String> selectedPreviewNodeIds;
  final List<double> previewTimes;
  final Set<String> enabledPreviewNodeIds;
  final ValueChanged<String>? onPreviewToggled;

  const AutoTree({
    super.key,
    required this.auto,
    required this.allPathNames,
    required this.undoStack,
    this.choreoTrajectories = const {},
    this.onRefreshChoreoTrajectories,
    this.onNodeHovered,
    this.exportButton,
    this.onSideSwapped,
    this.onAutoChanged,
    this.onEditPathPressed,
    this.selectedPreviewNodeIds = const {},
    this.previewTimes = const [],
    this.enabledPreviewNodeIds = const {},
    this.onPreviewToggled,
  });

  @override
  State<AutoTree> createState() => _AutoTreeState();
}

class _AutoTreeState extends State<AutoTree> {
  static const Size _nodeSize = Size(300, 141);

  final VisualGraphController _graphController = VisualGraphController();

  @override
  Widget build(BuildContext context) {
    final colorScheme = Theme.of(context).colorScheme;
    final warningMessages = _warningMessages();

    return Column(
      children: [
        Padding(
          padding: const EdgeInsets.symmetric(horizontal: 4),
          child: Row(
            children: [
              Expanded(
                child: Wrap(
                  crossAxisAlignment: WrapCrossAlignment.center,
                  spacing: 8,
                  children: [
                    FilledButton.icon(
                      key: const ValueKey('autoAddPathNode'),
                      onPressed: widget.allPathNames.isEmpty
                          ? null
                          : _addToolbarNode,
                      icon: const Icon(Icons.add),
                      label: const Text('Add Path'),
                    ),
                    FilledButton.icon(
                      key: const ValueKey('autoAddExternalCommandNode'),
                      onPressed: _addExternalCommandNode,
                      style: FilledButton.styleFrom(
                        backgroundColor: colorScheme.surfaceContainerHighest,
                        foregroundColor: colorScheme.onSurface,
                      ),
                      icon: const Icon(Icons.add),
                      label: const Text('Add Command'),
                    ),
                    if (warningMessages.isNotEmpty)
                      Tooltip(
                        message: warningMessages.join('\n'),
                        child: Semantics(
                          label: warningMessages.join('. '),
                          child: Row(
                            key: const ValueKey('autoGraphWarnings'),
                            mainAxisSize: MainAxisSize.min,
                            children: [
                              Icon(
                                Icons.warning_amber_rounded,
                                color: colorScheme.error,
                                size: 20,
                              ),
                              const SizedBox(width: 4),
                              Flexible(
                                child: Text(
                                  '${warningMessages.length} '
                                  '${warningMessages.length == 1 ? 'warning' : 'warnings'}',
                                  overflow: TextOverflow.ellipsis,
                                ),
                              ),
                            ],
                          ),
                        ),
                      ),
                  ],
                ),
              ),
              ?widget.exportButton,
              IconButton(
                tooltip: 'Move to Other Side',
                onPressed: widget.onSideSwapped,
                icon: const Icon(Icons.swap_horiz),
              ),
            ],
          ),
        ),
        const SizedBox(height: 4),
        StartingPoseTree(
          auto: widget.auto,
          undoStack: widget.undoStack,
          onAutoChanged: widget.onAutoChanged,
        ),
        const SizedBox(height: 8),
        Expanded(
          child: ClipRRect(
            borderRadius: BorderRadius.circular(8),
            child: ColoredBox(
              color: colorScheme.surfaceContainerLowest,
              child: Stack(
                children: [
                  VisualGraphEditor(
                    controller: _graphController,
                    fitToContentOnInitialLayout: true,
                    nodes: [
                      for (final node in widget.auto.nodes)
                        VisualGraphNode(
                          id: node.id,
                          position: node.editorPosition,
                          size: Size(
                            _nodeSize.width,
                            _nodeSize.height +
                                (node is ExternalCommandAutoNode ? 56 : 0) +
                                (_isPathMissing(node) ||
                                        _isCommandNameMissing(node)
                                    ? 28
                                    : 0) +
                                WaypointEventsSection.heightFor(
                                  node.events,
                                  MediaQuery.textScalerOf(context),
                                ),
                          ),
                          child: _buildNodeCard(node),
                        ),
                    ],
                    branches: [
                      for (final branch in widget.auto.branches)
                        VisualGraphBranch(
                          id: branch.id,
                          sourceId: branch.sourceId,
                          targetId: branch.targetId,
                          customBadge: true,
                          badgeSize: BranchEventChips.sizeFor(
                            branch.events.length,
                          ),
                          badge: Builder(
                            builder: (badgeContext) => BranchEventChips(
                              branchId: branch.id,
                              names: branch.events,
                              transitionBadge: _buildBranchBadge(branch),
                              onEditTransition: () => _editBranch(
                                branch.id,
                                (badgeContext.findRenderObject()! as RenderBox)
                                    .localToGlobal(Offset.zero),
                              ),
                              onAdd: (name) => _editBranchEvents(
                                branch.id,
                                (events) => events.add(name),
                              ),
                              onRemove: (index) => _editBranchEvents(
                                branch.id,
                                (events) => events.removeAt(index),
                              ),
                            ),
                          ),
                          color: _branchColor(branch),
                        ),
                    ],
                    onNodeMoved: _moveNode,
                    onConnect: _connectNodes,
                    onConnectToEmpty: _connectToNewNode,
                    onBranchTap: _editBranch,
                  ),
                  if (widget.previewTimes.length > 1)
                    Positioned(
                      top: 56,
                      right: 8,
                      bottom: 8,
                      child: Align(
                        alignment: Alignment.bottomRight,
                        child: _PreviewLegend(times: widget.previewTimes),
                      ),
                    ),
                  if (widget.auto.nodes.isEmpty)
                    const Positioned.fill(
                      child: IgnorePointer(
                        child: Center(
                          child: Text(
                            'Add a node to begin this auto',
                            key: ValueKey('autoEmptyGraph'),
                          ),
                        ),
                      ),
                    ),
                ],
              ),
            ),
          ),
        ),
      ],
    );
  }

  Widget _buildNodeCard(AutoNode node) {
    final colorScheme = Theme.of(context).colorScheme;
    final previewSelected = widget.selectedPreviewNodeIds.contains(node.id);
    final previewEnabled = widget.enabledPreviewNodeIds.contains(node.id);
    final onPreviewToggled = widget.onPreviewToggled;
    final incoming = widget.auto.branches
        .where((branch) => branch.targetId == node.id)
        .length;
    final outgoing = widget.auto.branches
        .where((branch) => branch.sourceId == node.id)
        .length;
    final pathNode = node is PathAutoNode ? node : null;
    final pathMissing = _isPathMissing(node);
    final selectableNames = widget.allPathNames.toSet().toList()..sort();
    if (pathNode?.pathName != null &&
        !selectableNames.contains(pathNode!.pathName)) {
      selectableNames.insert(0, pathNode.pathName!);
    }

    return MouseRegion(
      key: ValueKey('autoNode-${node.id}'),
      onEnter: (_) => widget.onNodeHovered?.call(node.id),
      onExit: (_) => widget.onNodeHovered?.call(null),
      child: Stack(
        clipBehavior: Clip.none,
        children: [
          Positioned.fill(
            top: 10,
            bottom: 10,
            child: Card(
              margin: const EdgeInsets.symmetric(vertical: 4),
              elevation: 4,
              color: colorScheme.surface,
              surfaceTintColor: colorScheme.surfaceTint,
              clipBehavior: Clip.antiAlias,
              child: Column(
                crossAxisAlignment: CrossAxisAlignment.stretch,
                children: [
                  GraphNodeDragHandle(
                    nodeId: node.id,
                    child: ColoredBox(
                      color: colorScheme.surfaceContainerHighest,
                      child: SizedBox(
                        height: 48,
                        child: Padding(
                          padding: const EdgeInsets.symmetric(horizontal: 4),
                          child: Row(
                            children: [
                              IconButton(
                                key: ValueKey('autoPreviewNode-${node.id}'),
                                tooltip: previewSelected
                                    ? 'Turn Node Preview Off'
                                    : 'Turn Node Preview On',
                                isSelected: previewSelected,
                                icon: const Icon(Icons.visibility_off),
                                selectedIcon: const Icon(Icons.visibility),
                                iconSize: 20,
                                onPressed:
                                    previewEnabled && onPreviewToggled != null
                                    ? () => onPreviewToggled(node.id)
                                    : null,
                              ),
                              Expanded(
                                child: Text(
                                  pathNode != null
                                      ? 'Path'
                                      : 'External Command',
                                  style: const TextStyle(
                                    fontWeight: FontWeight.w600,
                                  ),
                                ),
                              ),
                              GraphCountBadge(
                                icon: Icons.call_received_rounded,
                                count: incoming,
                                tooltip: '$incoming incoming branches',
                              ),
                              GraphCountBadge(
                                icon: Icons.call_made_rounded,
                                count: outgoing,
                                tooltip: '$outgoing outgoing branches',
                              ),
                              IconButton(
                                key: ValueKey('autoDeleteNode-${node.id}'),
                                tooltip: 'Delete Auto Node',
                                onPressed: () => _deleteNode(node.id),
                                color: colorScheme.error,
                                icon: const Icon(
                                  Icons.delete_outline,
                                  size: 20,
                                ),
                              ),
                            ],
                          ),
                        ),
                      ),
                    ),
                  ),
                  if (node is ExternalCommandAutoNode) ...[
                    Padding(
                      padding: const EdgeInsets.fromLTRB(10, 8, 10, 8),
                      child: _ExternalCommandField<String>(
                        key: ValueKey('autoCommandName-${node.id}'),
                        label: 'Command Name',
                        value: node.commandName,
                        parse: (name) => name,
                        onSubmitted: (name) => _setCommandName(node.id, name),
                      ),
                    ),
                    Padding(
                      padding: const EdgeInsets.fromLTRB(10, 0, 10, 8),
                      child: _buildCommandPreview(node),
                    ),
                  ],
                  if (pathNode != null)
                    Padding(
                      padding: const EdgeInsets.fromLTRB(10, 8, 6, 8),
                      child: Row(
                        children: [
                          Expanded(
                            child: InputDecorator(
                              key: ValueKey('autoNodePath-${node.id}'),
                              decoration: const InputDecoration(
                                labelText: 'Path',
                                border: OutlineInputBorder(),
                                isDense: true,
                              ),
                              child: DropdownButtonHideUnderline(
                                child: DropdownButton<String>(
                                  value: pathNode.pathName,
                                  isExpanded: true,
                                  isDense: true,
                                  hint: const Text('Select path'),
                                  items: [
                                    for (final pathName in selectableNames)
                                      DropdownMenuItem(
                                        value: pathName,
                                        child: Text(
                                          widget.allPathNames.contains(pathName)
                                              ? pathName
                                              : '$pathName (missing)',
                                          overflow: TextOverflow.ellipsis,
                                        ),
                                      ),
                                  ],
                                  onChanged: (pathName) =>
                                      _setNodePath(node.id, pathName),
                                ),
                              ),
                            ),
                          ),
                          IconButton(
                            tooltip: 'Open Path',
                            onPressed: pathMissing
                                ? null
                                : () => widget.onEditPathPressed?.call(
                                    pathNode.pathName,
                                  ),
                            icon: const Icon(Icons.open_in_new_rounded),
                          ),
                        ],
                      ),
                    ),
                  if (pathNode != null && pathMissing)
                    Padding(
                      padding: const EdgeInsets.fromLTRB(10, 0, 10, 8),
                      child: _TopologyBadge(
                        icon: Icons.warning_amber_rounded,
                        label: pathNode.pathName == null
                            ? 'Path unset'
                            : 'Missing path',
                        color: colorScheme.error,
                      ),
                    ),
                  if (_isCommandNameMissing(node))
                    Padding(
                      padding: const EdgeInsets.fromLTRB(10, 0, 10, 8),
                      child: _TopologyBadge(
                        icon: Icons.warning_amber_rounded,
                        label: 'Missing command name',
                        color: colorScheme.error,
                      ),
                    ),
                  WaypointEventsSection(
                    key: ValueKey('autoNodeEvents-${node.id}'),
                    names: node.events,
                    onAdd: (name) =>
                        _editNodeEvents(node.id, (events) => events.add(name)),
                    onRemove: (index) => _editNodeEvents(
                      node.id,
                      (events) => events.removeAt(index),
                    ),
                  ),
                ],
              ),
            ),
          ),
          if (incoming == 0 || outgoing == 0)
            Positioned(
              top: -8,
              left: 16,
              child: Row(
                mainAxisSize: MainAxisSize.min,
                children: [
                  if (incoming == 0)
                    const GraphCornerFlag(
                      icon: Icons.start_rounded,
                      label: 'Start',
                      color: Colors.green,
                    ),
                  if (incoming == 0 && outgoing == 0) const SizedBox(width: 4),
                  if (outgoing == 0)
                    const GraphCornerFlag(
                      icon: Icons.flag_outlined,
                      label: 'End',
                      color: Colors.red,
                    ),
                ],
              ),
            ),
          Positioned(
            top: 0,
            left: (_nodeSize.width - 28) / 2,
            child: GraphConnectorHandle(
              nodeId: node.id,
              side: GraphConnectorSide.top,
            ),
          ),
          Positioned(
            bottom: 0,
            left: (_nodeSize.width - 28) / 2,
            child: GraphConnectorHandle(
              nodeId: node.id,
              side: GraphConnectorSide.bottom,
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildCommandPreview(ExternalCommandAutoNode node) {
    final name = node.choreoTrajectory;
    final trajectory = widget.choreoTrajectories[name];
    final pickerKey = ValueKey('autoChoreoPreview-${node.id}');
    if (name == null) {
      return Row(
        children: [
          Expanded(
            child: _ExternalCommandField<double>(
              key: ValueKey('autoPreviewDelay-${node.id}'),
              label: 'Preview Delay (s)',
              value: node.previewDelaySeconds,
              keyboardType: const TextInputType.numberWithOptions(
                decimal: true,
              ),
              parse: _parsePreviewDelay,
              onSubmitted: (seconds) => _setPreviewDelay(node.id, seconds),
            ),
          ),
          const SizedBox(width: 8),
          Tooltip(
            message: 'Preview a Choreo trajectory',
            child: OutlinedButton.icon(
              key: pickerKey,
              onPressed: () => _chooseChoreoTrajectory(node),
              icon: const Icon(Icons.route_rounded, size: 18),
              label: const Text('Choreo'),
              style: OutlinedButton.styleFrom(
                padding: const EdgeInsets.symmetric(horizontal: 10),
              ),
            ),
          ),
        ],
      );
    }

    final missing = trajectory == null;
    return Row(
      children: [
        Expanded(
          child: Tooltip(
            message: missing
                ? '$name is missing or invalid. Using the preview delay.'
                : '$name · ${trajectory.totalTimeSeconds.toStringAsFixed(2)} s\n'
                      'Preview only. PPLib will not automatically follow this trajectory.',
            child: InkWell(
              key: pickerKey,
              onTap: () => _chooseChoreoTrajectory(node),
              child: InputDecorator(
                decoration: InputDecoration(
                  labelText: missing
                      ? 'Unavailable · ${node.previewDelaySeconds} s delay'
                      : 'Choreo preview',
                  isDense: true,
                  border: const OutlineInputBorder(),
                ),
                child: Row(
                  children: [
                    if (missing)
                      Icon(
                        Icons.warning_amber_rounded,
                        size: 18,
                        color: Theme.of(context).colorScheme.error,
                      ),
                    Expanded(
                      child: Text(
                        name,
                        maxLines: 1,
                        overflow: TextOverflow.ellipsis,
                      ),
                    ),
                    const Icon(Icons.arrow_drop_down),
                  ],
                ),
              ),
            ),
          ),
        ),
        IconButton(
          tooltip: 'Clear Choreo preview',
          icon: const Icon(Icons.close_rounded, size: 20),
          onPressed: () => _setChoreoTrajectory(node.id, null),
        ),
      ],
    );
  }

  bool _isPathMissing(AutoNode node) =>
      node is PathAutoNode &&
      (node.pathName == null || !widget.allPathNames.contains(node.pathName));

  bool _isCommandNameMissing(AutoNode node) =>
      node is ExternalCommandAutoNode && node.commandName.trim().isEmpty;

  Widget _buildBranchBadge(AutoBranch branch) {
    final transition = branch.transition;
    return Row(
      mainAxisSize: MainAxisSize.min,
      children: [
        if (transition is FinishedTransition) ...[
          const Icon(Icons.check_rounded, size: 16),
          const SizedBox(width: 3),
          const Flexible(child: Text('Finished')),
        ] else if (transition is ConditionTransition) ...[
          Icon(
            Icons.question_mark_rounded,
            size: 16,
            color: transition.conditionName?.trim().isEmpty ?? true
                ? Theme.of(context).colorScheme.error
                : null,
          ),
          const SizedBox(width: 3),
          Flexible(
            child: Text(
              transition.conditionName?.trim().isNotEmpty ?? false
                  ? transition.conditionName!
                  : 'Unset',
              overflow: TextOverflow.ellipsis,
            ),
          ),
        ],
      ],
    );
  }

  Color? _branchColor(AutoBranch branch) {
    final transition = branch.transition;
    if (transition is ConditionTransition &&
        (transition.conditionName == null ||
            transition.conditionName!.trim().isEmpty)) {
      return Theme.of(context).colorScheme.error;
    }
    return null;
  }

  List<String> _warningMessages() {
    final messages = [...widget.auto.diagnostics.warnings];
    for (final node in widget.auto.nodes.whereType<PathAutoNode>()) {
      final pathName = node.pathName;
      if (pathName != null && !widget.allPathNames.contains(pathName)) {
        messages.add(
          'Auto node ${node.id} references missing path "$pathName"',
        );
      }
    }
    return messages;
  }

  void _addExternalCommandNode() {
    final viewportCenter =
        _graphController.viewportCenterInScene ?? const Offset(300, 220);
    final node = ExternalCommandAutoNode(
      editorPosition: viewportCenter - _nodeSize.center(Offset.zero),
    );
    _performGraphChange(() => widget.auto.addNode(node.clone()));
  }

  void _setCommandName(String nodeId, String name) {
    final node = widget.auto.nodeById(nodeId);
    if (node is! ExternalCommandAutoNode || node.commandName == name) return;
    _performGraphChange(() {
      final current = widget.auto.nodeById(nodeId);
      if (current is ExternalCommandAutoNode) current.commandName = name;
    });
  }

  double? _parsePreviewDelay(String text) {
    final seconds = double.tryParse(text);
    if (seconds == null || !seconds.isFinite || seconds < 0) {
      _showMessage('Enter a finite preview delay of zero seconds or more.');
      return null;
    }
    return seconds;
  }

  void _setPreviewDelay(String nodeId, double seconds) {
    final node = widget.auto.nodeById(nodeId);
    if (node is! ExternalCommandAutoNode ||
        node.previewDelaySeconds == seconds) {
      return;
    }
    _performGraphChange(() {
      final current = widget.auto.nodeById(nodeId);
      if (current is ExternalCommandAutoNode) {
        current.previewDelaySeconds = seconds;
      }
    });
  }

  Future<void> _chooseChoreoTrajectory(ExternalCommandAutoNode node) async {
    final refresh = widget.onRefreshChoreoTrajectories;
    final trajectories = refresh == null
        ? widget.choreoTrajectories
        : await refresh();
    if (!mounted || widget.auto.nodeById(node.id) != node) return;
    final names = trajectories.keys.toList()..sort();
    final selected = await showDialog<String>(
      context: context,
      builder: (context) => AlertDialog(
        title: const Text('Choreo Preview'),
        scrollable: true,
        content: SizedBox(
          width: 420,
          child: Column(
            crossAxisAlignment: CrossAxisAlignment.start,
            children: [
              const Text(
                'Preview only. PPLib will not automatically follow this trajectory.',
              ),
              const SizedBox(height: 12),
              if (names.isEmpty)
                const Text('No valid .traj files found in deploy/choreo.'),
              for (final name in names)
                ListTile(
                  key: ValueKey('autoChooseChoreo-$name'),
                  title: Text(name),
                  trailing: Text(
                    '${trajectories[name]!.totalTimeSeconds.toStringAsFixed(2)} s',
                  ),
                  selected: name == node.choreoTrajectory,
                  onTap: () => Navigator.of(context).pop(name),
                ),
            ],
          ),
        ),
        actions: [
          TextButton(
            onPressed: Navigator.of(context).pop,
            child: const Text('Cancel'),
          ),
        ],
      ),
    );
    if (!mounted || selected == null) return;
    _setChoreoTrajectory(node.id, selected);
  }

  void _setChoreoTrajectory(String nodeId, String? name) {
    final node = widget.auto.nodeById(nodeId);
    if (node is! ExternalCommandAutoNode || node.choreoTrajectory == name) {
      return;
    }
    _performGraphChange(() {
      final current = widget.auto.nodeById(nodeId);
      if (current is ExternalCommandAutoNode) current.choreoTrajectory = name;
    });
  }

  Future<void> _addToolbarNode() async {
    final pathName = await _choosePath();
    if (!mounted || pathName == null) {
      return;
    }
    final viewportCenter =
        _graphController.viewportCenterInScene ?? const Offset(300, 220);
    final node = PathAutoNode(
      pathName: pathName,
      editorPosition: viewportCenter - _nodeSize.center(Offset.zero),
    );
    _performGraphChange(() => widget.auto.addNode(node.clone()));
  }

  Future<void> _connectNodes(GraphConnectionRequest request) async {
    if (!widget.auto.canAddBranch(request.sourceId, request.targetId)) {
      _showMessage('That connection would create a cycle');
      return;
    }
    final transition = await _chooseTransition(
      widget.auto.nodeById(request.sourceId)!,
    );
    if (!mounted || transition == null) {
      return;
    }
    if (!widget.auto.canAddBranch(
      request.sourceId,
      request.targetId,
      transition: transition,
    )) {
      _showMessage('That transition is not allowed from this node');
      return;
    }
    final branch = AutoBranch(
      sourceId: request.sourceId,
      targetId: request.targetId,
      transition: transition,
    );
    _performGraphChange(() => widget.auto.addBranch(branch.clone()));
  }

  Future<void> _connectToNewNode(GraphEmptyConnectionRequest request) async {
    final type = await showDialog<String>(
      context: context,
      builder: (context) => SimpleDialog(
        title: const Text('Add Node'),
        children: [
          if (widget.allPathNames.isNotEmpty)
            SimpleDialogOption(
              onPressed: () => Navigator.of(context).pop('path'),
              child: const Text('Path'),
            ),
          SimpleDialogOption(
            onPressed: () => Navigator.of(context).pop('external'),
            child: const Text('External Command'),
          ),
        ],
      ),
    );
    if (!mounted || type == null) return;
    final position = request.scenePosition - _nodeSize.center(Offset.zero);
    final AutoNode node;
    if (type == 'path') {
      final pathName = await _choosePath();
      if (!mounted || pathName == null) return;
      node = PathAutoNode(pathName: pathName, editorPosition: position);
    } else {
      node = ExternalCommandAutoNode(editorPosition: position);
    }
    final sourceId = request.existingNodeIsSource ? request.nodeId : node.id;
    final targetId = request.existingNodeIsSource ? node.id : request.nodeId;
    final source = request.existingNodeIsSource
        ? widget.auto.nodeById(sourceId)
        : node;
    if (source == null) return;
    final transition = await _chooseTransition(source);
    if (!mounted || transition == null) {
      return;
    }
    if (request.existingNodeIsSource &&
        transition is FinishedTransition &&
        _hasFinishedBranch(request.nodeId)) {
      _showMessage('This node already has a finished transition');
      return;
    }

    final branch = AutoBranch(
      sourceId: sourceId,
      targetId: targetId,
      transition: transition,
    );
    _performGraphChange(() {
      if (!widget.auto.addNode(node.clone())) {
        return;
      }
      if (!widget.auto.addBranch(branch.clone())) {
        widget.auto.removeNode(node.id);
      }
    });
  }

  Future<void> _editBranch(String branchId, Offset globalPosition) async {
    AutoBranch? branch;
    for (final candidate in widget.auto.branches) {
      if (candidate.id == branchId) {
        branch = candidate;
        break;
      }
    }
    if (branch == null) {
      return;
    }
    final result = await showDialog<_TransitionDialogResult>(
      context: context,
      anchorPoint: globalPosition,
      builder: (context) => _AutoTransitionDialog(
        initialTransition: branch!.transition,
        showPreviewDistance:
            widget.auto.nodeById(branch.sourceId) is PathAutoNode,
        finishedEnabled: !_hasFinishedBranch(
          branch.sourceId,
          excludingBranchId: branch.id,
        ),
        allowDelete: true,
      ),
    );
    if (!mounted || result == null) {
      return;
    }
    if (result.delete) {
      _performGraphChange(() => widget.auto.removeBranch(branchId));
      return;
    }
    final transition = result.transition;
    if (transition == null) {
      return;
    }
    if (transition is FinishedTransition &&
        _hasFinishedBranch(branch.sourceId, excludingBranchId: branch.id)) {
      _showMessage('This node already has a finished transition');
      return;
    }
    ProjectConditionRegistry.register(
      transition is ConditionTransition ? transition.conditionName : null,
    );
    _performGraphChange(() {
      for (final candidate in widget.auto.branches) {
        if (candidate.id == branchId) {
          candidate.transition = transition.clone();
          break;
        }
      }
    });
  }

  Future<String?> _choosePath() {
    final pathNames = widget.allPathNames.toSet().toList()..sort();
    if (pathNames.isEmpty) {
      return Future.value();
    }
    return showDialog<String>(
      context: context,
      builder: (context) => SimpleDialog(
        title: const Text('Select Path'),
        children: [
          for (final pathName in pathNames)
            SimpleDialogOption(
              key: ValueKey('autoChoosePath-$pathName'),
              onPressed: () => Navigator.of(context).pop(pathName),
              child: Padding(
                padding: const EdgeInsets.symmetric(vertical: 6),
                child: Text(pathName),
              ),
            ),
        ],
      ),
    );
  }

  Future<AutoTransition?> _chooseTransition(AutoNode source) async {
    final result = await showDialog<_TransitionDialogResult>(
      context: context,
      builder: (context) => _AutoTransitionDialog(
        initialTransition: const FinishedTransition(),
        showPreviewDistance: source is PathAutoNode,
        finishedEnabled: !_hasFinishedBranch(source.id),
      ),
    );
    return result?.transition;
  }

  bool _hasFinishedBranch(String sourceId, {String? excludingBranchId}) {
    return widget.auto.branches.any(
      (branch) =>
          branch.id != excludingBranchId &&
          branch.sourceId == sourceId &&
          branch.transition is FinishedTransition,
    );
  }

  void _setNodePath(String nodeId, String? pathName) {
    final node = widget.auto.nodeById(nodeId);
    if (node is! PathAutoNode || node.pathName == pathName) {
      return;
    }
    _performGraphChange(() {
      final current = widget.auto.nodeById(nodeId);
      if (current is PathAutoNode) {
        current.pathName = pathName;
      }
    });
  }

  void _deleteNode(String nodeId) {
    _performGraphChange(() => widget.auto.removeNode(nodeId));
    if (widget.onNodeHovered != null) {
      widget.onNodeHovered!(null);
    }
  }

  void _moveNode(String nodeId, Offset oldPosition, Offset newPosition) {
    if (oldPosition == newPosition) {
      return;
    }
    _performGraphChange(() {
      widget.auto.nodeById(nodeId)?.editorPosition = newPosition;
    });
  }

  void _editNodeEvents(String nodeId, void Function(List<String>) edit) {
    _performGraphChange(() {
      final node = widget.auto.nodeById(nodeId);
      if (node != null) edit(node.events);
      widget.auto.registerEvents();
    });
  }

  void _editBranchEvents(String branchId, void Function(List<String>) edit) {
    _performGraphChange(() {
      final branch = widget.auto.branches.firstWhere(
        (branch) => branch.id == branchId,
      );
      edit(branch.events);
      widget.auto.registerEvents();
    });
  }

  void _performGraphChange(VoidCallback execute) {
    final oldGraph = widget.auto.snapshotGraph();
    widget.undoStack.add(
      Change<AutoGraphSnapshot>(
        oldGraph,
        () {
          setState(() {
            final startId = widget.auto.previewStartId;
            execute();
            widget.auto.reconcileNodePreviews(startId);
          });
          widget.onAutoChanged?.call();
        },
        (snapshot) {
          setState(() => widget.auto.restoreGraph(snapshot));
          widget.onAutoChanged?.call();
        },
      ),
    );
  }

  void _showMessage(String message) {
    ScaffoldMessenger.of(context)
      ..hideCurrentSnackBar()
      ..showSnackBar(SnackBar(content: Text(message)));
  }
}

class _PreviewLegend extends StatelessWidget {
  final List<double> times;

  const _PreviewLegend({required this.times});

  @override
  Widget build(BuildContext context) {
    final scheme = Theme.of(context).colorScheme;
    return Card(
      margin: EdgeInsets.zero,
      child: SingleChildScrollView(
        primary: false,
        padding: const EdgeInsets.symmetric(horizontal: 10, vertical: 6),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.start,
          children: [
            for (final (index, seconds) in times.indexed)
              Row(
                mainAxisSize: MainAxisSize.min,
                children: [
                  Icon(
                    Icons.circle,
                    size: 10,
                    color: previewRouteColor(scheme, index),
                  ),
                  const SizedBox(width: 8),
                  Text('${seconds.toStringAsFixed(2)} s'),
                ],
              ),
          ],
        ),
      ),
    );
  }
}

class _TopologyBadge extends StatelessWidget {
  final IconData icon;
  final String label;
  final Color? color;

  const _TopologyBadge({required this.icon, required this.label, this.color});

  @override
  Widget build(BuildContext context) {
    final resolvedColor = color ?? Theme.of(context).colorScheme.onSurface;
    return Row(
      mainAxisSize: MainAxisSize.min,
      children: [
        Icon(icon, size: 14, color: resolvedColor),
        const SizedBox(width: 2),
        Text(label, style: TextStyle(fontSize: 11, color: resolvedColor)),
      ],
    );
  }
}

class _TransitionDialogResult {
  final AutoTransition? transition;
  final bool delete;

  const _TransitionDialogResult.transition(this.transition) : delete = false;

  const _TransitionDialogResult.delete() : transition = null, delete = true;
}

enum _AutoTransitionKind { finished, condition }

class _AutoTransitionDialog extends StatefulWidget {
  final AutoTransition initialTransition;
  final bool finishedEnabled;
  final bool showPreviewDistance;
  final bool allowDelete;

  const _AutoTransitionDialog({
    required this.initialTransition,
    required this.finishedEnabled,
    required this.showPreviewDistance,
    this.allowDelete = false,
  });

  @override
  State<_AutoTransitionDialog> createState() => _AutoTransitionDialogState();
}

class _AutoTransitionDialogState extends State<_AutoTransitionDialog> {
  late _AutoTransitionKind _kind;
  TextEditingController? _conditionController;
  late final TextEditingController _previewDistanceController;
  String? _previewDistanceError;

  @override
  void initState() {
    super.initState();
    _kind = widget.initialTransition is FinishedTransition
        ? _AutoTransitionKind.finished
        : _AutoTransitionKind.condition;
    if (_kind == _AutoTransitionKind.finished && !widget.finishedEnabled) {
      _kind = _AutoTransitionKind.condition;
    }
    _previewDistanceController = TextEditingController(
      text: widget.initialTransition is ConditionTransition
          ? (widget.initialTransition as ConditionTransition)
                .previewDistanceMeters
                .toString()
          : ConditionTransition.defaultPreviewDistanceMeters.toString(),
    );
  }

  @override
  void dispose() {
    _previewDistanceController.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    final colorScheme = Theme.of(context).colorScheme;
    final initialCondition = widget.initialTransition is ConditionTransition
        ? (widget.initialTransition as ConditionTransition).conditionName ?? ''
        : '';

    return AlertDialog(
      title: const Text('Branch Transition'),
      content: SizedBox(
        width: 420,
        child: Column(
          mainAxisSize: MainAxisSize.min,
          crossAxisAlignment: CrossAxisAlignment.stretch,
          children: [
            SegmentedButton<_AutoTransitionKind>(
              segments: [
                ButtonSegment(
                  value: _AutoTransitionKind.finished,
                  enabled: widget.finishedEnabled,
                  icon: const Icon(Icons.check_rounded),
                  label: const Text('Finished'),
                ),
                const ButtonSegment(
                  value: _AutoTransitionKind.condition,
                  icon: Icon(Icons.question_mark_rounded),
                  label: Text('Condition'),
                ),
              ],
              selected: {_kind},
              onSelectionChanged: (selection) {
                setState(() => _kind = selection.single);
              },
            ),
            if (_kind == _AutoTransitionKind.condition) ...[
              const SizedBox(height: 16),
              Autocomplete<String>(
                initialValue: TextEditingValue(text: initialCondition),
                optionsBuilder: (value) {
                  final query = value.text.trim().toLowerCase();
                  final conditions =
                      ProjectConditionRegistry.conditions.toList()..sort();
                  return conditions.where(
                    (condition) =>
                        query.isEmpty ||
                        condition.toLowerCase().contains(query),
                  );
                },
                onSelected: (condition) {
                  _conditionController?.text = condition;
                },
                fieldViewBuilder:
                    (context, controller, focusNode, onSubmitted) {
                      _conditionController = controller;
                      return TextField(
                        key: const ValueKey('autoConditionName'),
                        controller: controller,
                        focusNode: focusNode,
                        autofocus: true,
                        decoration: const InputDecoration(
                          labelText: 'Condition Name',
                          hintText: 'Select or create a condition',
                          border: OutlineInputBorder(),
                        ),
                        onSubmitted: (_) => _save(),
                      );
                    },
              ),
              if (widget.showPreviewDistance) ...[
                const SizedBox(height: 12),
                TextField(
                  key: const ValueKey('autoConditionPreviewDistance'),
                  controller: _previewDistanceController,
                  keyboardType: const TextInputType.numberWithOptions(
                    decimal: true,
                  ),
                  decoration: InputDecoration(
                    labelText: 'Preview Distance (m)',
                    helperText: 'Used as the handoff distance when previewing conditions',
                    errorText: _previewDistanceError,
                    border: const OutlineInputBorder(),
                  ),
                ),
              ],
            ],
          ],
        ),
      ),
      actions: [
        if (widget.allowDelete)
          TextButton.icon(
            key: const ValueKey('autoDeleteBranch'),
            onPressed: () =>
                Navigator.of(context)
                    .pop(const _TransitionDialogResult.delete()),
            icon: Icon(Icons.delete_forever_rounded, color: colorScheme.error),
            label: Text('Delete', style: TextStyle(color: colorScheme.error)),
          ),
        TextButton(
          onPressed: Navigator.of(context).pop,
          child: const Text('Cancel'),
        ),
        FilledButton(
          key: const ValueKey('autoSaveTransition'),
          onPressed: _save,
          child: const Text('Save'),
        ),
      ],
    );
  }

  void _save() {
    final previewDistance = num.tryParse(_previewDistanceController.text);
    if (_kind == _AutoTransitionKind.condition &&
        (previewDistance == null ||
            !previewDistance.isFinite ||
            previewDistance < 0)) {
      setState(() => _previewDistanceError = 'Enter a non-negative number');
      return;
    }
    final transition = switch (_kind) {
      _AutoTransitionKind.finished => const FinishedTransition(),
      _AutoTransitionKind.condition => ConditionTransition(
        conditionName: _emptyToNull(_conditionController?.text),
        previewDistanceMeters: previewDistance!,
      ),
    };
    if (transition is ConditionTransition) {
      ProjectConditionRegistry.register(transition.conditionName);
    }
    Navigator.of(context).pop(_TransitionDialogResult.transition(transition));
  }

  static String? _emptyToNull(String? value) {
    final trimmed = value?.trim();
    return trimmed == null || trimmed.isEmpty ? null : trimmed;
  }
}

class _ExternalCommandField<T> extends StatefulWidget {
  final String label;
  final T value;
  final T? Function(String) parse;
  final ValueChanged<T> onSubmitted;
  final TextInputType? keyboardType;

  const _ExternalCommandField({
    super.key,
    required this.label,
    required this.value,
    required this.parse,
    required this.onSubmitted,
    this.keyboardType,
  });

  @override
  State<_ExternalCommandField<T>> createState() =>
      _ExternalCommandFieldState<T>();
}

class _ExternalCommandFieldState<T> extends State<_ExternalCommandField<T>> {
  late final TextEditingController _controller;
  final FocusNode _focusNode = FocusNode();

  @override
  void initState() {
    super.initState();
    _controller = TextEditingController(text: widget.value.toString());
    _focusNode.addListener(_onFocusChanged);
  }

  void _onFocusChanged() {
    if (!_focusNode.hasFocus) _submit();
  }

  void _submit() {
    if (_controller.text == widget.value.toString()) return;
    final value = widget.parse(_controller.text);
    if (value == null) {
      _controller.text = widget.value.toString();
    } else {
      widget.onSubmitted(value);
    }
  }

  @override
  void didUpdateWidget(covariant _ExternalCommandField<T> oldWidget) {
    super.didUpdateWidget(oldWidget);
    if (oldWidget.value != widget.value &&
        _controller.text != widget.value.toString()) {
      _controller.text = widget.value.toString();
    }
  }

  @override
  void dispose() {
    _focusNode.removeListener(_onFocusChanged);
    _focusNode.dispose();
    _controller.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) => TextField(
    controller: _controller,
    focusNode: _focusNode,
    keyboardType: widget.keyboardType,
    decoration: InputDecoration(
      labelText: widget.label,
      border: const OutlineInputBorder(),
      isDense: true,
    ),
    onSubmitted: (_) => _submit(),
    onTapOutside: (_) => _focusNode.unfocus(),
  );
}
