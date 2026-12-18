import 'package:pathplanner/auto/pathplanner_auto.dart';
import 'package:pathplanner/path/graph.dart';

/// Selection of the connected part of this auto to preview.
extension AutoPreviewSelection on PathPlannerAuto {
  Set<String> get previewNodeIds => {
    for (final node in nodes)
      if (node.previewEnabled) node.id,
  };

  String? get previewStartId {
    for (final root in rootNodes) {
      if (root.previewEnabled) return root.id;
    }
    return null;
  }

  Set<String> get eligiblePreviewNodeIds {
    final selected = previewNodeIds;
    if (selected.isEmpty) {
      return {for (final root in rootNodes) root.id};
    }
    return {
      ...selected,
      for (final branch in branches)
        if (selected.contains(branch.sourceId)) branch.targetId,
    };
  }

  void toggleNodePreview(String id) {
    final node = nodeById(id);
    if (node == null) return;
    if (node.previewEnabled) {
      final startId = previewStartId;
      node.previewEnabled = false;
      reconcileNodePreviews(startId);
    } else if (eligiblePreviewNodeIds.contains(id)) {
      node.previewEnabled = true;
    }
  }

  /// Drop nodes whose selected chain back to the chosen start was broken.
  void reconcileNodePreviews(String? startId) {
    final selected = previewNodeIds;
    if (selected.isEmpty) return;
    var reachable = <String>{};
    if (startId != null &&
        selected.contains(startId) &&
        rootNodes.any((root) => root.id == startId)) {
      reachable = GraphAlgorithms.reachableNodeIds(
        startId,
        branches.where(
          (branch) =>
              selected.contains(branch.sourceId) &&
              selected.contains(branch.targetId),
        ),
      );
    }
    for (final node in nodes) {
      node.previewEnabled = reachable.contains(node.id);
    }
  }
}
