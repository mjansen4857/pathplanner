import 'dart:async';

import 'package:file/memory.dart';
import 'package:flutter/gestures.dart';
import 'package:material_ui/material_ui.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/path/graph.dart';
import 'package:pathplanner/path/path.dart' as path_model;
import 'package:pathplanner/path/simulation/path_simulator.dart';
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/path/waypoint.dart';
import 'package:pathplanner/config/robot_config.dart';
import 'package:pathplanner/util/path_painter_util.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/dialogs/simulation_export_dialog.dart';
import 'package:pathplanner/widgets/editor/graph_editor/path_graph_node_card.dart';
import 'package:pathplanner/widgets/editor/graph_editor/graph_node_badges.dart';
import 'package:pathplanner/widgets/editor/preview_route_color.dart';
import 'package:pathplanner/widgets/editor/graph_editor/visual_graph_editor.dart';
import 'package:pathplanner/widgets/editor/path_painter.dart';
import 'package:pathplanner/widgets/editor/preview_seekbar.dart';
import 'package:pathplanner/widgets/editor/split_path_editor.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:pathplanner/widgets/number_text_field.dart';
import 'package:shared_preferences/shared_preferences.dart';
import 'package:undo/undo.dart';

void main() {
  late path_model.Path path;
  late SharedPreferences prefs;
  late ChangeStack undoStack;
  late FieldImage fieldImage;

  setUp(() async {
    final fs = MemoryFileSystem();
    fs.directory('/paths').createSync(recursive: true);
    path = path_model.Path.defaultPath(name: 'Path', pathDir: '/paths', fs: fs);
    undoStack = ChangeStack();
    fieldImage = FieldImage.official(OfficialField.chargedUp);
    SharedPreferences.setMockInitialValues({
      PrefsKeys.treeOnRight: true,
      PrefsKeys.robotWidth: 1.0,
      PrefsKeys.robotLength: 0.8,
      PrefsKeys.bumperOffsetX: 0.0,
      PrefsKeys.bumperOffsetY: 0.0,
      PrefsKeys.showRobotDetails: false,
      PrefsKeys.showGrid: true,
      PrefsKeys.snapToGuidelines: true,
    });
    prefs = await SharedPreferences.getInstance();
  });

  Future<void> pumpEditor(WidgetTester tester) async {
    await tester.binding.setSurfaceSize(const Size(1500, 900));
    await tester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: SplitPathEditor(
            prefs: prefs,
            path: path,
            fieldImage: fieldImage,
            undoStack: undoStack,
          ),
        ),
      ),
    );
    await tester.pumpAndSettle();
  }

  test(
    'default distance path can be simulated with project preferences',
    () async {
      final outcome = await PathSimulator.simulatePathInBackground(
        path,
        RobotConfig.fromPrefs(prefs),
      );

      expect(outcome.failure, isNull, reason: outcome.failure?.message);
      expect(outcome.result!.traversals, hasLength(1));
    },
  );

  Future<void> panFieldIntoView(WidgetTester tester) async {
    final field = find.byKey(const ValueKey('pathFieldGesture'));
    final location = tester.getTopLeft(field) + const Offset(100, 100);
    final gesture = await tester.createGesture(
      kind: PointerDeviceKind.trackpad,
    );
    await gesture.panZoomStart(location);
    await gesture.panZoomUpdate(location, pan: const Offset(-50, 0));
    await tester.pump();
    await gesture.panZoomUpdate(location, pan: const Offset(-450, 0));
    await tester.pump();
    await gesture.panZoomEnd();
    await tester.pumpAndSettle();
  }

  Future<void> doubleClickField(
    WidgetTester tester,
    Translation2d position,
  ) async {
    await panFieldIntoView(tester);
    final field = find.byKey(const ValueKey('pathFieldGesture'));
    final box = tester.renderObject<RenderBox>(field);
    final location = box.localToGlobal(
      PathPainterUtil.pointToPixelOffset(
        position,
        PathPainter.scale,
        fieldImage,
      ),
    );
    await tester.tapAt(location, kind: PointerDeviceKind.mouse);
    await tester.pump(const Duration(milliseconds: 60));
    await tester.tapAt(location, kind: PointerDeviceKind.mouse);
    await tester.pumpAndSettle();
  }

  testWidgets(
    'field double click appends a pose to the sole end in one undo step',
    (tester) async {
      await pumpEditor(tester);
      final endId = path.leafNodes.single.id;
      const position = Translation2d(1.3, -0.8);
      await doubleClickField(tester, position);
      expect(path.nodes, hasLength(3));
      final added = path.nodes.last;
      expect(added.waypoint, isA<PoseWaypoint>());
      expect(added.waypoint.position.x, closeTo(position.x, 1e-8));
      expect(added.waypoint.position.y, closeTo(position.y, 1e-8));
      expect((added.waypoint as PoseWaypoint).rotation, const Rotation2d());
      expect(path.branches.last.sourceId, endId);
      expect(path.branches.last.targetId, added.id);
      expect(path.branches.last.transition, isA<DistanceTransition>());
      expect(
        path.fs.file('/paths/Path.path').readAsStringSync(),
        contains(added.id),
      );
      undoStack.undo();
      await tester.pumpAndSettle();
      expect(path.nodes, hasLength(2));
      expect(path.branches, hasLength(1));
      expect(undoStack.canUndo, isFalse);
      undoStack.redo();
      await tester.pumpAndSettle();
      expect(path.nodes.last.id, added.id);
      expect(path.branches.last.targetId, added.id);
    },
  );

  testWidgets(
    'field double click leaves a new pose unconnected with multiple ends',
    (tester) async {
      final extra = path_model.PathNode(
        waypoint: TranslationWaypoint(position: const Translation2d(-2, -1)),
        editorPosition: const Offset(480, 600),
      );
      path.addNode(extra);
      path.addBranch(
        path_model.PathBranch(
          sourceId: path.nodes.first.id,
          targetId: extra.id,
        ),
      );
      await pumpEditor(tester);
      expect(path.leafNodes, hasLength(2));
      await doubleClickField(tester, const Translation2d(2, 1));
      expect(path.nodes, hasLength(4));
      expect(path.branches, hasLength(2));
      expect(path.nodes.last.waypoint, isA<PoseWaypoint>());
      expect(
        path.branches.any((branch) => branch.targetId == path.nodes.last.id),
        isFalse,
      );
      expect(find.byType(AlertDialog), findsNothing);
    },
  );

  testWidgets('a single-node path is treated as the sole end', (tester) async {
    path.removeNode(path.nodes.last.id);
    final rootId = path.nodes.single.id;
    await pumpEditor(tester);
    await doubleClickField(tester, const Translation2d(0, -1));
    expect(path.branches.single.sourceId, rootId);
    expect(path.branches.single.targetId, path.nodes.last.id);
  });

  testWidgets('waypoint chips edit directly on the card and support undo', (
    tester,
  ) async {
    await pumpEditor(tester);
    final id = path.nodes.first.id;
    final section = find.byKey(ValueKey('waypointEvents-$id'));
    await tester.tap(
      find.descendant(of: section, matching: find.byIcon(Icons.add_rounded)),
    );
    await tester.pumpAndSettle();
    expect(find.byType(AlertDialog), findsNothing);
    expect(find.byKey(ValueKey('pathNodeSettingsPanel-$id')), findsNothing);
    await tester.enterText(find.byType(TextField).last, '  Intake  ');
    await tester.pumpAndSettle();
    await tester.tap(find.text('Create “Intake”'));
    await tester.pumpAndSettle();
    expect(path.nodes.first.waypoint.events, ['Intake']);
    expect(
      find.descendant(of: section, matching: find.text('Intake')),
      findsOneWidget,
    );
    undoStack.undo();
    await tester.pumpAndSettle();
    expect(path.nodes.first.waypoint.events, isEmpty);
    undoStack.redo();
    await tester.pumpAndSettle();
    await tester.tap(
      find.descendant(of: section, matching: find.byIcon(Icons.close_rounded)),
    );
    await tester.pumpAndSettle();
    expect(path.nodes.first.waypoint.events, isEmpty);
  });

  testWidgets(
    'branch chips edit inline, preserve duplicate positions and undo once per drag',
    (tester) async {
      path.branches.first.events = [
        path_model.BranchEvent(name: 'Intake', position: 0.2),
        path_model.BranchEvent(name: 'Intake', position: 0.8),
      ];
      await pumpEditor(tester);
      final id = path.branches.first.id;
      final first = find.byKey(ValueKey('branchEventChip-$id-0'));
      expect(first, findsOneWidget);
      expect(find.byType(AlertDialog), findsNothing);
      await tester.tap(
        find.descendant(of: first, matching: find.byIcon(Icons.close_rounded)),
      );
      await tester.pumpAndSettle();
      expect(path.branches.first.events.single.position, 0.8);
      final chipBounds = tester.getRect(first);
      await tester.tap(find.byKey(ValueKey('branchEventPercent-$id-0')));
      await tester.pumpAndSettle();
      final slider = tester.widget<Slider>(
        find.byKey(ValueKey('branchEventPosition-$id-0')),
      );
      final sliderBounds = tester.getRect(
        find.byKey(ValueKey('branchEventPosition-$id-0')),
      );
      expect(tester.getRect(first), chipBounds);
      expect(sliderBounds.left, greaterThanOrEqualTo(chipBounds.right));
      expect(sliderBounds.top, lessThan(chipBounds.bottom));
      slider.onChanged!(0.6);
      await tester.pump();
      expect(path.branches.first.events.single.position, 0.8);
      slider.onChangeEnd!(0.6);
      await tester.pumpAndSettle();
      expect(path.branches.first.events.single.position, 0.6);
      undoStack.undo();
      await tester.pumpAndSettle();
      expect(path.branches.first.events.single.position, 0.8);
      undoStack.undo();
      await tester.pumpAndSettle();
      expect(path.branches.first.events.map((event) => event.position), [
        0.2,
        0.8,
      ]);
      await tester.tapAt(const Offset(5, 5));
      await tester.pumpAndSettle();
      await tester.tap(find.byKey(ValueKey('editBranchTransition-$id')));
      await tester.pumpAndSettle();
      expect(find.text('Edit Branch'), findsOneWidget);
      expect(
        find.descendant(
          of: find.byType(AlertDialog),
          matching: find.text('Events'),
        ),
        findsNothing,
      );
      await tester.tap(find.text('Cancel'));
      await tester.pumpAndSettle();
    },
  );

  testWidgets(
    'long event stacks stay on the existing branch without rerouting',
    (tester) async {
      path.nodes.first.waypoint.events = [
        'Deploy the intake mechanism',
        'Prepare the shooter for scoring',
        'Acquire',
        'Acquire',
      ];
      path.branches.first.events = [
        for (var index = 0; index < 8; index++)
          path_model.BranchEvent(name: 'Event $index', position: index / 8),
      ];
      await pumpEditor(tester);
      // Check the actual painted route, not just the badge's collision box.
      final dynamic painter = tester
          .widgetList<CustomPaint>(find.byType(CustomPaint))
          .map((paint) => paint.painter)
          .firstWhere(
            (painter) =>
                painter.runtimeType.toString() == '_GraphBranchPainter',
          );
      final dynamic layout = painter.layouts.first;
      final points = (layout.points as List).cast<Offset>();
      final center = layout.badgeCenter as Offset;
      expect(
        List.generate(points.length - 1, (index) {
          final a = points[index];
          final b = points[index + 1];
          final vertical =
              (a.dx - center.dx).abs() < 0.001 &&
              (b.dx - center.dx).abs() < 0.001 &&
              (center.dy - a.dy) * (center.dy - b.dy) <= 0;
          final horizontal =
              (a.dy - center.dy).abs() < 0.001 &&
              (b.dy - center.dy).abs() < 0.001 &&
              (center.dx - a.dx) * (center.dx - b.dx) <= 0;
          return vertical || horizontal;
        }).any((crossesBadge) => crossesBadge),
        isTrue,
        reason: 'the event stack must be centered on the existing branch',
      );
      expect(tester.takeException(), isNull);
      expect(find.byIcon(Icons.close_rounded), findsNWidgets(12));
      path.branches.first.events.clear();
      await pumpEditor(tester);
      final dynamic plainPainter = tester
          .widgetList<CustomPaint>(find.byType(CustomPaint))
          .map((paint) => paint.painter)
          .firstWhere(
            (painter) =>
                painter.runtimeType.toString() == '_GraphBranchPainter',
          );
      expect(
        plainPainter.layouts.first.points,
        points,
        reason: 'event labels must not change branch routing',
      );
    },
  );

  testWidgets('shows graph cards and a stopped zero-time seekbar', (
    tester,
  ) async {
    await pumpEditor(tester);

    expect(find.byType(VisualGraphEditor), findsOneWidget);
    expect(
      tester
          .widget<VisualGraphEditor>(find.byType(VisualGraphEditor))
          .fitToContentOnInitialLayout,
      isTrue,
    );
    expect(find.byType(PathPainter), findsNothing);
    expect(
      find.byKey(ValueKey('graphNode-${path.nodes.first.id}')),
      findsOneWidget,
    );
    expect(
      find.byKey(ValueKey('graphNode-${path.nodes.last.id}')),
      findsOneWidget,
    );
    expect(find.text('Start'), findsOneWidget);
    expect(find.text('End'), findsOneWidget);

    final seekbar = tester.widget<PreviewSeekbar>(find.byType(PreviewSeekbar));
    expect(seekbar.enabled, isFalse);
    expect(seekbar.totalPathTime, 0);
    expect(seekbar.previewController.value, 0);
    expect(seekbar.previewController.isAnimating, isFalse);

    expect(find.text('Constraint Zones'), findsNothing);
    expect(find.text('Event Markers'), findsNothing);
    expect(find.text('Point Towards Zones'), findsNothing);
  });

  testWidgets('toolbar adds a disconnected field-centered node with undo', (
    tester,
  ) async {
    await pumpEditor(tester);
    await tester.tap(find.byKey(const ValueKey('addPathNodeButton')));
    await tester.pumpAndSettle();
    await tester.tap(find.text('Translation waypoint').last);
    await tester.pumpAndSettle();

    expect(path.nodes, hasLength(3));
    expect(path.branches, hasLength(1));
    expect(path.nodes.last.waypoint, isA<TranslationWaypoint>());
    expect(path.nodes.last.waypoint.position, const Translation2d());
    expect(find.byKey(const ValueKey('pathGraphDiagnostics')), findsOneWidget);

    undoStack.undo();
    await tester.pumpAndSettle();
    expect(path.nodes, hasLength(2));
    undoStack.redo();
    await tester.pumpAndSettle();
    expect(path.nodes, hasLength(3));
  });

  testWidgets('toolbar creates a point-towards waypoint', (tester) async {
    await pumpEditor(tester);
    await tester.tap(find.byKey(const ValueKey('addPathNodeButton')));
    await tester.pumpAndSettle();

    expect(find.text('Point towards waypoint'), findsOneWidget);
    await tester.tap(find.text('Point towards waypoint'));
    await tester.pumpAndSettle();

    final waypoint = path.nodes.last.waypoint as PointTowardsWaypoint;
    expect(waypoint.position, const Translation2d());
    expect(waypoint.targetPosition, PointTowardsWaypoint.defaultTargetPosition);
    expect(waypoint.rotationOffset, const Rotation2d());
    expect(waypoint.unprofiled, isFalse);
  });

  testWidgets('leaf tolerances depend on node and waypoint type', (
    tester,
  ) async {
    await pumpEditor(tester);
    final start = path.nodes.first;
    final end = path.nodes.last;
    await tester.tap(find.byKey(ValueKey('graphNode-${end.id}')));
    await tester.pump();

    expect(
      find.byKey(ValueKey('pathNodeDistanceTolerance-${start.id}')),
      findsNothing,
    );
    expect(
      find.byKey(ValueKey('pathNodeDistanceTolerance-${end.id}')),
      findsOneWidget,
    );
    expect(
      find.byKey(ValueKey('pathNodeAngleTolerance-${end.id}')),
      findsOneWidget,
    );

    final typeSelector = find.byKey(ValueKey('pathNodeType-${end.id}'));
    await tester.ensureVisible(typeSelector);
    await tester.tap(typeSelector);
    await tester.pumpAndSettle();
    await tester.tap(find.text('Translation waypoint').last);
    await tester.pumpAndSettle();
    expect(path.nodeById(end.id)!.waypoint, isA<TranslationWaypoint>());
    expect(
      find.byKey(ValueKey('pathNodeDistanceTolerance-${end.id}')),
      findsOneWidget,
    );
    expect(
      find.byKey(ValueKey('pathNodeAngleTolerance-${end.id}')),
      findsNothing,
    );
  });

  testWidgets(
    'waypoint constraint toggle enables manual edits and supports undo',
    (tester) async {
      await prefs.setDouble(PrefsKeys.defaultMaxVel, 2.5);
      await pumpEditor(tester);
      final id = path.nodes.first.id;
      await tester.tap(find.byKey(ValueKey('graphNode-$id')));
      await tester.pump();
      final toggle = find.byKey(ValueKey('pathNodeUseDefaultConstraints-$id'));
      final field = find.byKey(ValueKey('pathNodeMaxVelocity-$id'));
      expect(tester.widget<SwitchListTile>(toggle).value, isTrue);
      expect(tester.widget<NumberTextField>(field).enabled, isFalse);
      expect(path.nodeById(id)!.waypoint.maxVelocity, 2.5);
      await tester.ensureVisible(toggle);
      await tester.tap(toggle);
      await tester.pump();
      expect(path.nodeById(id)!.waypoint.useDefaultConstraints, isFalse);
      expect(tester.widget<NumberTextField>(field).enabled, isTrue);
      undoStack.undo();
      await tester.pump();
      expect(path.nodeById(id)!.waypoint.useDefaultConstraints, isTrue);
      expect(tester.widget<NumberTextField>(field).enabled, isFalse);
      undoStack.redo();
      await tester.pump();
      expect(path.nodeById(id)!.waypoint.useDefaultConstraints, isFalse);
    },
  );

  for (final offset in [const Offset(-600, -900), const Offset(5000, 5200)]) {
    testWidgets('graph cards remain interactive at $offset', (tester) async {
      for (final node in path.nodes) {
        node.editorPosition += offset;
      }
      await pumpEditor(tester);
      final node = path.nodes.first;
      final id = node.id;
      final card = find.byKey(ValueKey('graphNode-$id'));
      final header = find.descendant(
        of: card,
        matching: find.byType(GraphNodeDragHandle),
      );
      final mouse = await tester.createGesture(kind: PointerDeviceKind.mouse);
      await mouse.addPointer();
      addTearDown(mouse.removePointer);
      final start = tester.getCenter(header);
      await mouse.moveTo(start);
      await tester.pump();
      final paint = tester.widget<CustomPaint>(
        find.byWidgetPredicate(
          (widget) => widget is CustomPaint && widget.painter is PathPainter,
        ),
      );
      expect((paint.painter as PathPainter).hoveredNodeId, id);

      final before = node.editorPosition;
      const delta = Offset(45, 30);
      await mouse.down(start);
      await mouse.moveBy(delta);
      await mouse.up();
      await tester.pumpAndSettle();
      expect(path.nodeById(id)!.editorPosition, isNot(before));
      expect(
        (tester.getCenter(header) - (start + delta)).distance,
        lessThan(1),
      );
      await tester.tap(header);
      await tester.pump();
      expect(find.byKey(ValueKey('pathNodeSettingsPanel-$id')), findsOneWidget);
    });
  }

  testWidgets('selected pose node opens its settings in a floating panel', (
    tester,
  ) async {
    await pumpEditor(tester);
    final start = path.nodes.first;
    final card = find.byKey(ValueKey('graphNode-${start.id}'));
    final heading = find.byKey(ValueKey('pathNodeHeading-${start.id}'));
    final constraintsSection = find.byKey(
      ValueKey('pathNodeConstraintsSection-${start.id}'),
    );
    final maxVelocity = find.byKey(ValueKey('pathNodeMaxVelocity-${start.id}'));

    expect(
      PathGraphNodeCard.sizeFor(path, start).height,
      greaterThan(PathGraphNodeCard.cardSize.height),
    );
    expect(heading, findsNothing);
    await tester.tap(card);
    await tester.pump();

    final panel = find.byKey(ValueKey('pathNodeSettingsPanel-${start.id}'));
    expect(panel, findsOneWidget);
    expect(heading, findsOneWidget);
    expect(constraintsSection, findsOneWidget);
    expect(maxVelocity, findsOneWidget);
    expect(
      tester.getTopLeft(constraintsSection).dy,
      greaterThanOrEqualTo(tester.getBottomLeft(heading).dy),
    );
    expect(
      tester.getBottomLeft(constraintsSection).dy,
      lessThanOrEqualTo(tester.getTopLeft(maxVelocity).dy),
    );
    expect(
      tester.getRect(panel).contains(tester.getRect(heading).center),
      isTrue,
    );
    expect(
      tester.getSize(panel).height,
      lessThan(540),
      reason: 'the panel should shrink to the height of its settings',
    );
    expect(
      find.descendant(of: panel, matching: find.byType(BackdropFilter)),
      findsOneWidget,
    );
    expect(tester.takeException(), isNull);
  });

  testWidgets(
    'point-towards settings conditionally show inheritance and warnings',
    (tester) async {
      final fs = path.fs;
      final first = path_model.PathNode(
        waypoint: PointTowardsWaypoint(
          position: const Translation2d(-2, 1),
          targetPosition: const Translation2d(1, 2),
        ),
        editorPosition: const Offset(80, 80),
      );
      final second = path_model.PathNode(
        waypoint: PointTowardsWaypoint(
          position: const Translation2d(-2, -1),
          targetPosition: const Translation2d(3, 4),
        ),
        editorPosition: const Offset(420, 80),
      );
      final child = path_model.PathNode(
        waypoint: PointTowardsWaypoint(
          position: const Translation2d(),
          inheritTargetFromParent: true,
        ),
        editorPosition: const Offset(250, 430),
      );
      path = path_model.Path(
        name: 'Point settings',
        nodes: [first, second, child],
        branches: [
          path_model.PathBranch(sourceId: second.id, targetId: child.id),
          path_model.PathBranch(sourceId: first.id, targetId: child.id),
        ],
        fs: fs,
        pathDir: '/paths',
      );
      await pumpEditor(tester);

      expect(
        find.byKey(ValueKey('pathNodeTargetPreview-${first.id}')),
        findsOneWidget,
      );
      expect(find.text('Target: 1.00, 2.00'), findsOneWidget);
      expect(
        find.byKey(ValueKey('pathNodeInheritedTarget-${child.id}')),
        findsOneWidget,
      );
      expect(find.text('Target inherited'), findsOneWidget);
      expect(
        find.byKey(ValueKey('pathNodeTargetPreview-${child.id}')),
        findsNothing,
      );
      expect(
        find.byKey(ValueKey('pathNodeRotationOffsetPreview-${child.id}')),
        findsOneWidget,
      );
      expect(find.text('Offset: 0.0°'), findsNWidgets(3));
      expect(
        tester
            .getTopLeft(
              find.byKey(ValueKey('pathNodeInheritedTarget-${child.id}')),
            )
            .dy,
        greaterThan(tester.getTopLeft(find.text('End')).dy),
      );

      BoxDecoration badgeDecoration(Finder badge) =>
          tester
                  .widget<Container>(
                    find.descendant(
                      of: badge,
                      matching: find.byType(Container),
                    ),
                  )
                  .decoration!
              as BoxDecoration;
      final targetDecoration = badgeDecoration(
        find.byKey(ValueKey('pathNodeTargetPreview-${first.id}')),
      );
      final inheritedDecoration = badgeDecoration(
        find.byKey(ValueKey('pathNodeInheritedTarget-${child.id}')),
      );
      final offsetDecoration = badgeDecoration(
        find.byKey(ValueKey('pathNodeRotationOffsetPreview-${child.id}')),
      );
      expect(inheritedDecoration.color, targetDecoration.color);
      expect(offsetDecoration.color, isNot(inheritedDecoration.color));

      await tester.tap(find.byKey(ValueKey('graphNode-${first.id}')));
      await tester.pump();
      expect(
        find.byKey(ValueKey('pathNodeInheritTarget-${first.id}')),
        findsNothing,
      );
      expect(
        find.byKey(ValueKey('pathNodeTargetX-${first.id}')),
        findsOneWidget,
      );
      expect(
        find.byKey(ValueKey('pathNodeRotationOffset-${first.id}')),
        findsOneWidget,
      );
      await tester.tap(find.byKey(const ValueKey('closePathNodeSettings')));
      await tester.pump();

      await tester.tap(find.byKey(ValueKey('graphNode-${child.id}')));
      await tester.pump();
      expect(find.byKey(ValueKey('pathNodeTargetX-${child.id}')), findsNothing);
      expect(find.byKey(ValueKey('pathNodeTargetY-${child.id}')), findsNothing);
      final rotationOffset = find.byKey(
        ValueKey('pathNodeRotationOffset-${child.id}'),
      );
      expect(rotationOffset, findsOneWidget);
      expect(
        find.byKey(ValueKey('pathNodeUnprofiled-${child.id}')),
        findsOneWidget,
      );
      final inheritToggle = find.byKey(
        ValueKey('pathNodeInheritTarget-${child.id}'),
      );
      final warning = find.byKey(
        ValueKey('pathNodeMultiplePointParentsWarning-${child.id}'),
      );
      expect(inheritToggle, findsOneWidget);
      expect(warning, findsOneWidget);
      expect(
        (child.waypoint as PointTowardsWaypoint).targetPosition,
        const Translation2d(3, 4),
      );

      await tester.enterText(rotationOffset, '45');
      await tester.testTextInput.receiveAction(TextInputAction.done);
      await tester.pumpAndSettle();
      expect(
        (child.waypoint as PointTowardsWaypoint).rotationOffset.degrees,
        closeTo(45, 0.001),
      );
      expect(find.text('Offset: 45.0°'), findsOneWidget);

      await tester.ensureVisible(inheritToggle);
      await tester.tap(inheritToggle);
      await tester.pumpAndSettle();
      expect(warning, findsNothing);
      expect(
        find.byKey(ValueKey('pathNodeTargetX-${child.id}')),
        findsOneWidget,
      );
      expect(
        find.byKey(ValueKey('pathNodeTargetY-${child.id}')),
        findsOneWidget,
      );
    },
  );

  testWidgets('path export waits for the latest successful simulation', (
    tester,
  ) async {
    final requests = <Completer<PathSimulationOutcome>>[];
    await tester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: SplitPathEditor(
            prefs: prefs,
            path: path,
            fieldImage: fieldImage,
            undoStack: undoStack,
            simulatePath: (_, _) {
              requests.add(Completer<PathSimulationOutcome>());
              return requests.last.future;
            },
          ),
        ),
      ),
    );
    IconButton exportButton() =>
        tester.widget(find.byKey(const ValueKey('exportSimulationButton')));
    expect(exportButton().onPressed, isNull);
    final result = PathSimulator.simulateTraversals(
      PathSimulator.previewTraversals(path),
      PathRobotConfigSnapshot.fromRobotConfig(RobotConfig.fromPrefs(prefs)),
    );
    requests.single.complete(result);
    await tester.pump();
    expect(exportButton().onPressed, isNotNull);

    final editor = tester.widget<VisualGraphEditor>(
      find.byType(VisualGraphEditor),
    );
    final start = path.nodes.first;
    editor.onNodeMoved!(start.id, start.editorPosition, const Offset(160, 140));
    await tester.pump();
    // The previous preview can still play, but can no longer be exported.
    expect(
      tester.widget<PreviewSeekbar>(find.byType(PreviewSeekbar)).enabled,
      isTrue,
    );
    expect(exportButton().onPressed, isNull);
    undoStack.undo();
    requests[1].complete(result);
    await tester.pump();
    expect(exportButton().onPressed, isNull);
    requests[2].complete(
      const PathSimulationOutcome.failed(
        PathSimulationFailure(PathSimulationFailureKind.invalidPath, 'Invalid'),
      ),
    );
    await tester.pump();
    expect(exportButton().onPressed, isNull);
    expect(exportButton().tooltip, contains('No simulated routes'));
  });

  testWidgets('preview animates and shows both route colors at a shared end', (
    tester,
  ) async {
    final branch = path.branches.single;
    path.addBranch(
      path_model.PathBranch(
        sourceId: branch.sourceId,
        targetId: branch.targetId,
      ),
    );
    await tester.binding.setSurfaceSize(const Size(1500, 900));
    await tester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: SplitPathEditor(
            prefs: prefs,
            path: path,
            fieldImage: fieldImage,
            undoStack: undoStack,
            simulatePath: (path, config) async =>
                PathSimulator.simulateTraversals(
                  PathSimulator.previewTraversals(path),
                  PathRobotConfigSnapshot.fromRobotConfig(config),
                ),
          ),
        ),
      ),
    );
    await tester.pump();
    await tester.pump();

    final seekbar = tester.widget<PreviewSeekbar>(find.byType(PreviewSeekbar));
    expect(seekbar.enabled, isTrue);
    expect(seekbar.totalPathTime, greaterThan(0));
    expect(seekbar.previewController.isAnimating, isTrue);
    final endTimes = find.byKey(
      ValueKey('pathNodeRuntime-${path.nodes.last.id}'),
    );
    final flags = tester.widgetList<GraphCornerFlag>(
      find.descendant(of: endTimes, matching: find.byType(GraphCornerFlag)),
    );
    final scheme = Theme.of(tester.element(endTimes)).colorScheme;
    expect(flags.map((flag) => flag.color), [
      scheme.primary,
      previewRouteColor(scheme, 1),
    ]);
    seekbar.previewController.stop();
    await tester.tap(find.byTooltip('Export Image'));
    await tester.pump();
    final dialog = tester.widget<SimulationExportDialog>(
      find.byType(SimulationExportDialog),
    );
    expect(dialog.name, path.name);
    expect(dialog.routes, hasLength(2));
  });

  testWidgets('clicking empty graph space deselects the waypoint', (
    tester,
  ) async {
    await pumpEditor(tester);
    final start = path.nodes.first;
    await tester.tap(find.byKey(ValueKey('graphNode-${start.id}')));
    await tester.pump();
    expect(
      find.byKey(ValueKey('pathNodeSettingsPanel-${start.id}')),
      findsOneWidget,
    );

    final graph = find.byType(VisualGraphEditor);
    await tester.tap(
      find.descendant(of: graph, matching: find.byTooltip('Fit Graph to View')),
    );
    await tester.pumpAndSettle();
    await tester.tapAt(tester.getTopLeft(graph) + const Offset(24, 24));
    await tester.pump();

    expect(find.byType(PathGraphNodeSettingsPanel), findsNothing);
  });

  testWidgets('condition branch edits its preview handoff distance', (
    tester,
  ) async {
    await pumpEditor(tester);
    final branch = path.branches.single;
    await tester.tap(find.byKey(ValueKey('editBranchTransition-${branch.id}')));
    await tester.pumpAndSettle();
    await tester.tap(find.byKey(const ValueKey('pathTransitionType')));
    await tester.pumpAndSettle();
    await tester.tap(find.text('Condition').last);
    await tester.pumpAndSettle();
    await tester.enterText(
      find.byKey(const ValueKey('pathTransitionCondition')),
      'ready',
    );
    await tester.enterText(
      find.byKey(const ValueKey('pathConditionPreviewDistance')),
      '0.8',
    );
    await tester.tap(find.byKey(const ValueKey('savePathTransitionButton')));
    await tester.pumpAndSettle();

    final transition = path.branches.single.transition as ConditionTransition;
    expect(transition.conditionName, 'ready');
    expect(transition.previewDistanceMeters, 0.8);
    expect(
      find.descendant(
        of: find.byKey(ValueKey('graphBranchBadge-${branch.id}')),
        matching: find.textContaining('0.80 m'),
      ),
      findsNothing,
    );
  });

  testWidgets('field viewport extends behind the side panel', (tester) async {
    await pumpEditor(tester);
    final gesture = find.byKey(const ValueKey('pathFieldGesture'));
    final viewer = find.ancestor(
      of: gesture,
      matching: find.byType(InteractiveViewer),
    );

    expect(viewer, findsOneWidget);
    expect(tester.getSize(viewer), const Size(1500, 900));
    expect(
      tester
          .getRect(viewer)
          .overlaps(tester.getRect(find.byType(VisualGraphEditor))),
      isTrue,
    );
    expect(
      tester.getRect(viewer).contains(tester.getRect(gesture).center),
      isTrue,
    );
  });

  testWidgets('branch deletion creates a saveable draft and is undoable', (
    tester,
  ) async {
    await pumpEditor(tester);
    final branchId = path.branches.single.id;
    await tester.tap(find.byKey(ValueKey('editBranchTransition-$branchId')));
    await tester.pumpAndSettle();
    expect(find.text('Edit Branch'), findsOneWidget);
    await tester.tap(find.byKey(const ValueKey('deletePathBranchButton')));
    await tester.pumpAndSettle();

    expect(path.branches, isEmpty);
    expect(path.diagnostics.hasWarnings, isTrue);
    expect(find.byKey(const ValueKey('pathGraphDiagnostics')), findsOneWidget);

    undoStack.undo();
    await tester.pumpAndSettle();
    expect(path.branches, hasLength(1));
  });

  testWidgets('cycle-producing connector is rejected', (tester) async {
    await pumpEditor(tester);
    final startTop = find.byKey(
      ValueKey('graphConnector-${path.nodes.first.id}-top'),
    );
    final endBottom = find.byKey(
      ValueKey('graphConnector-${path.nodes.last.id}-bottom'),
    );

    await tester.dragFrom(
      tester.getCenter(startTop),
      tester.getCenter(endBottom) - tester.getCenter(startTop),
      kind: PointerDeviceKind.mouse,
    );
    await tester.pumpAndSettle();

    expect(path.branches, hasLength(1));
    expect(find.text('That branch would create a cycle.'), findsOneWidget);
    expect(find.text('Create Branch'), findsNothing);
  });

  testWidgets('connector-to-empty cancellation is transactional', (
    tester,
  ) async {
    await pumpEditor(tester);
    final connector = find.byKey(
      ValueKey('graphConnector-${path.nodes.first.id}-bottom'),
    );
    final start = tester.getCenter(connector);
    await tester.dragFrom(
      start,
      const Offset(300, 80),
      kind: PointerDeviceKind.mouse,
    );
    await tester.pumpAndSettle();
    expect(find.text('Create Branch'), findsOneWidget);
    await tester.tap(find.byKey(const ValueKey('newConnectedWaypointType')));
    await tester.pumpAndSettle();
    expect(find.text('Point towards waypoint'), findsOneWidget);
    await tester.tap(find.text('Translation waypoint').last);
    await tester.pumpAndSettle();

    await tester.tap(find.text('Cancel'));
    await tester.pumpAndSettle();
    expect(path.nodes, hasLength(2));
    expect(path.branches, hasLength(1));
  });

  testWidgets('field anchor drag commits one undoable node edit', (
    tester,
  ) async {
    await pumpEditor(tester);
    final node = path.nodes.last;
    final original = node.waypoint.position;
    final painterFinder = find.byWidgetPredicate(
      (widget) => widget is CustomPaint && widget.painter is PathPainter,
    );
    final location =
        PathPainterUtil.pointToPixelOffset(
          original,
          PathPainter.scale,
          fieldImage,
        ) +
        tester.getTopLeft(painterFinder);
    final meterPixels = PathPainterUtil.metersToPixels(
      1,
      PathPainter.scale,
      fieldImage,
    );

    await tester.dragFrom(
      location,
      Offset(meterPixels, 0),
      kind: PointerDeviceKind.mouse,
    );
    await tester.pumpAndSettle();
    expect(
      path.nodeById(node.id)!.waypoint.position.x,
      closeTo(original.x + 1, 0.06),
    );

    undoStack.undo();
    await tester.pumpAndSettle();
    expect(
      path.nodeById(node.id)!.waypoint.position.x,
      closeTo(original.x, 0.01),
    );
  });

  testWidgets(
    'inherited target drag wins hit testing and commits one undo step',
    (tester) async {
      final fs = path.fs;
      final parent = path_model.PathNode(
        waypoint: PointTowardsWaypoint(
          position: const Translation2d(-2, 0),
          targetPosition: const Translation2d(),
        ),
        editorPosition: const Offset(100, 80),
      );
      final child = path_model.PathNode(
        waypoint: PointTowardsWaypoint(
          position: const Translation2d(),
          targetPosition: const Translation2d(),
          inheritTargetFromParent: true,
        ),
        editorPosition: const Offset(100, 500),
      );
      path = path_model.Path(
        name: 'Inherited drag',
        nodes: [parent, child],
        branches: [
          path_model.PathBranch(sourceId: parent.id, targetId: child.id),
        ],
        fs: fs,
        pathDir: '/paths',
      );
      await pumpEditor(tester);
      await tester.tap(find.byKey(ValueKey('graphNode-${child.id}')));
      await tester.pump();

      await panFieldIntoView(tester);

      final painterFinder = find.byWidgetPredicate(
        (widget) => widget is CustomPaint && widget.painter is PathPainter,
      );
      final targetLocation =
          PathPainterUtil.pointToPixelOffset(
            const Translation2d(),
            PathPainter.scale,
            fieldImage,
          ) +
          tester.getTopLeft(painterFinder);
      final meterPixels = PathPainterUtil.metersToPixels(
        1,
        PathPainter.scale,
        fieldImage,
      );

      await tester.dragFrom(
        targetLocation,
        Offset(meterPixels, 0),
        kind: PointerDeviceKind.mouse,
      );
      await tester.pumpAndSettle();

      expect(path.nodeById(child.id)!.waypoint.position, const Translation2d());
      expect(
        (path.nodeById(parent.id)!.waypoint as PointTowardsWaypoint)
            .targetPosition
            .x,
        closeTo(1, 0.06),
      );
      expect(
        (path.nodeById(child.id)!.waypoint as PointTowardsWaypoint)
            .targetPosition
            .x,
        closeTo(1, 0.06),
      );
      expect(undoStack.canUndo, isTrue);

      undoStack.undo();
      await tester.pumpAndSettle();
      expect(undoStack.canUndo, isFalse);
      expect(
        (path.nodeById(parent.id)!.waypoint as PointTowardsWaypoint)
            .targetPosition,
        const Translation2d(),
      );
      expect(
        (path.nodeById(child.id)!.waypoint as PointTowardsWaypoint)
            .targetPosition,
        const Translation2d(),
      );

      undoStack.redo();
      await tester.pumpAndSettle();
      expect(
        (path.nodeById(child.id)!.waypoint as PointTowardsWaypoint)
            .targetPosition
            .x,
        closeTo(1, 0.06),
      );
    },
  );

  testWidgets('field click selects and centers by stable node id', (
    tester,
  ) async {
    await pumpEditor(tester);
    final node = path.nodes.first;
    final painterFinder = find.byWidgetPredicate(
      (widget) => widget is CustomPaint && widget.painter is PathPainter,
    );
    final location =
        PathPainterUtil.pointToPixelOffset(
          node.waypoint.position,
          PathPainter.scale,
          fieldImage,
        ) +
        tester.getTopLeft(painterFinder);

    await tester.tapAt(location);
    await tester.pump(const Duration(milliseconds: 300));
    await tester.pumpAndSettle();

    final paint = tester.widget<CustomPaint>(painterFinder);
    expect((paint.painter as PathPainter).selectedNodeId, node.id);
  });
}
