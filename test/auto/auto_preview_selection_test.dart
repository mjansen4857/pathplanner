import 'package:file/memory.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/auto/auto_preview_selection.dart';
import 'package:pathplanner/auto/pathplanner_auto.dart';

void main() {
  PathPlannerAuto graph(List<String> ids, List<(String, String)> edges) {
    return PathPlannerAuto(
      name: 'Test',
      autoDir: '/autos',
      fs: MemoryFileSystem(),
      nodes: [
        for (final id in ids) PathAutoNode(id: id, editorPosition: Offset.zero),
      ],
      branches: [
        for (final (source, target) in edges)
          AutoBranch(sourceId: source, targetId: target),
      ],
    );
  }

  test('selection starts at one root and grows one edge at a time', () {
    final auto = graph(['a', 'b', 'c', 'd'], [('a', 'b'), ('b', 'c')]);
    expect(auto.previewNodeIds, isEmpty);
    expect(auto.eligiblePreviewNodeIds, {'a', 'd'});
    auto.toggleNodePreview('b');
    expect(auto.previewNodeIds, isEmpty);
    auto.toggleNodePreview('a');
    expect(auto.eligiblePreviewNodeIds, {'a', 'b'});
    auto.toggleNodePreview('d');
    auto.toggleNodePreview('c');
    expect(auto.previewNodeIds, {'a'});
    auto.toggleNodePreview('b');
    expect(auto.eligiblePreviewNodeIds, {'a', 'b', 'c'});
    auto.toggleNodePreview('c');
    auto.toggleNodePreview('b');
    expect(auto.previewNodeIds, {'a'});
    expect(auto.eligiblePreviewNodeIds, {'a', 'b'});
    auto.toggleNodePreview('a');
    expect(auto.eligiblePreviewNodeIds, {'a', 'd'});
    auto.toggleNodePreview('d');
    expect(auto.previewNodeIds, {'d'});
  });

  test('a shared child stays selected while a selected route reaches it', () {
    final auto = graph(
      ['start', 'left', 'right', 'join', 'end'],
      [
        ('start', 'left'),
        ('start', 'right'),
        ('left', 'join'),
        ('right', 'join'),
        ('join', 'end'),
      ],
    );
    for (final node in auto.nodes) {
      auto.toggleNodePreview(node.id);
    }
    auto.toggleNodePreview('left');
    expect(auto.previewNodeIds, {'start', 'right', 'join', 'end'});
    auto.toggleNodePreview('right');
    expect(auto.previewNodeIds, {'start'});
    expect(auto.eligiblePreviewNodeIds, {'start', 'left', 'right'});
  });

  test('graph edits prune disconnected nodes until a new root is chosen', () {
    final auto = graph(['a', 'b', 'c'], [('a', 'b'), ('b', 'c')]);
    for (final node in auto.nodes) {
      auto.toggleNodePreview(node.id);
    }
    final startId = auto.previewStartId;
    final before = auto.snapshotGraph();
    auto.removeBranch(auto.branches.first.id);
    auto.reconcileNodePreviews(startId);
    expect(auto.previewNodeIds, {'a'});
    expect(auto.eligiblePreviewNodeIds, {'a'});
    auto.restoreGraph(before);
    expect(auto.previewNodeIds, {'a', 'b', 'c'});
    auto.removeNode('a');
    auto.reconcileNodePreviews(startId);
    expect(auto.previewNodeIds, isEmpty);
    expect(auto.eligiblePreviewNodeIds, {'b'});
  });

  test(
    'loaded flags honor the first enabled start and its selected routes',
    () {
      final auto = graph(
        ['a', 'b', 'c', 'd', 'e'],
        [('a', 'b'), ('b', 'c'), ('d', 'e')],
      );
      for (final node in auto.nodes) {
        node.previewEnabled = node.id != 'b';
      }
      expect(auto.previewStartId, 'a');
      auto.reconcileNodePreviews(auto.previewStartId);
      expect(auto.previewNodeIds, {'a'});
      auto.nodeById('a')!.previewEnabled = false;
      auto.nodeById('c')!.previewEnabled = true;
      expect(auto.previewStartId, isNull);
      auto.reconcileNodePreviews(auto.previewStartId);
      expect(auto.previewNodeIds, isEmpty);
    },
  );
}
