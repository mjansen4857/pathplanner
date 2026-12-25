import 'package:file/memory.dart';
import 'package:pathplanner/widgets/editor/graph_editor/path_branch_event_chips.dart';
import 'package:pathplanner/services/project_event_registry.dart';
import 'package:flutter/gestures.dart';
import 'package:material_ui/material_ui.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/path/graph.dart';
import 'package:pathplanner/path/path.dart' as path_model;
import 'package:pathplanner/auto/pathplanner_auto.dart';
import 'package:pathplanner/util/path_painter_util.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/editor/path_painter.dart';
import 'package:pathplanner/widgets/editor/preview_seekbar.dart';
import 'package:pathplanner/widgets/editor/split_auto_editor.dart';
import 'package:pathplanner/widgets/editor/graph_editor/visual_graph_editor.dart';
import 'package:pathplanner/widgets/editor/tree_widgets/auto_tree.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';
import 'package:undo/undo.dart';

void main() {
  for (final (type, side) in [
    ('Path', GraphConnectorSide.top),
    ('Path', GraphConnectorSide.bottom),
    ('External Command', GraphConnectorSide.top),
    ('External Command', GraphConnectorSide.bottom),
  ]) {
    testWidgets('connects a new $type at ${side.name} with undo', (
      tester,
    ) async {
      await tester.binding.setSurfaceSize(const Size(1000, 800));
      addTearDown(() => tester.binding.setSurfaceSize(null));
      final source = ExternalCommandAutoNode(
        commandName: 'Start',
        editorPosition: const Offset(50, 50),
      );
      final auto = PathPlannerAuto(
        name: 'Test',
        nodes: [source],
        autoDir: '/autos',
        fs: MemoryFileSystem(),
      );
      final undoStack = ChangeStack();
      await tester.pumpWidget(
        MaterialApp(
          home: Scaffold(
            body: AutoTree(
              auto: auto,
              allPathNames: const ['Test Path'],
              undoStack: undoStack,
            ),
          ),
        ),
      );
      await tester.pumpAndSettle();
      final editor = tester.widget<VisualGraphEditor>(
        find.byType(VisualGraphEditor),
      );
      final pending = editor.onConnectToEmpty!(
        GraphEmptyConnectionRequest(
          nodeId: source.id,
          side: side,
          scenePosition: const Offset(200, 450),
          globalPosition: const Offset(200, 450),
        ),
      );
      await tester.pumpAndSettle();
      await tester.tap(find.widgetWithText(SimpleDialogOption, type));
      await tester.pumpAndSettle();
      if (type == 'Path') {
        await tester.tap(
          find.byKey(const ValueKey('autoChoosePath-Test Path')),
        );
        await tester.pumpAndSettle();
      }
      expect(auto.nodes, hasLength(1));
      final newNodeIsSource = side == GraphConnectorSide.top;
      await tester.tap(find.text('Condition'));
      await tester.pumpAndSettle();
      expect(
        find.byKey(const ValueKey('autoConditionPreviewDistance')),
        newNodeIsSource && type == 'Path' ? findsOneWidget : findsNothing,
      );
      await tester.tap(find.text('Finished'));
      await tester.pumpAndSettle();
      await tester.tap(find.byKey(const ValueKey('autoSaveTransition')));
      await tester.pumpAndSettle();
      await pending;
      expect(auto.nodes, hasLength(2));
      expect(auto.nodes.last.type, type == 'Path' ? 'path' : 'external');
      expect(
        auto.branches.single.sourceId,
        newNodeIsSource ? auto.nodes.last.id : source.id,
      );
      expect(
        auto.branches.single.targetId,
        newNodeIsSource ? source.id : auto.nodes.last.id,
      );
      expect(auto.branches.single.transition, isA<FinishedTransition>());
      undoStack.undo();
      await tester.pumpAndSettle();
      expect(auto.nodes, hasLength(1));
      expect(auto.branches, isEmpty);
      undoStack.redo();
      await tester.pumpAndSettle();
      expect(auto.nodes, hasLength(2));
      expect(auto.branches, hasLength(1));
      expect(tester.takeException(), isNull);
    });
  }

  testWidgets(
    'external command names and preview delays edit, undo and redo without paths',
    (tester) async {
      await tester.binding.setSurfaceSize(const Size(1000, 800));
      addTearDown(() => tester.binding.setSurfaceSize(null));
      final auto = PathPlannerAuto.defaultAuto(
        autoDir: '/autos',
        fs: MemoryFileSystem(),
      );
      final undoStack = ChangeStack();
      await tester.pumpWidget(
        MaterialApp(
          home: Scaffold(
            body: AutoTree(
              auto: auto,
              allPathNames: const [],
              undoStack: undoStack,
            ),
          ),
        ),
      );
      await tester.tap(
        find.byKey(const ValueKey('autoAddExternalCommandNode')),
      );
      await tester.pumpAndSettle();
      expect(auto.nodes.single, isA<ExternalCommandAutoNode>());
      expect(find.text('Missing command name'), findsOneWidget);
      expect(auto.diagnostics.configurationWarnings, hasLength(1));
      final id = auto.nodes.single.id;
      final field = find.descendant(
        of: find.byKey(ValueKey('autoCommandName-$id')),
        matching: find.byType(TextField),
      );
      await tester.enterText(field, 'Run Intake');
      await tester.testTextInput.receiveAction(TextInputAction.done);
      await tester.pumpAndSettle();
      expect(
        (auto.nodes.single as ExternalCommandAutoNode).commandName,
        'Run Intake',
      );
      expect(find.text('Missing command name'), findsNothing);
      expect(auto.diagnostics.configurationWarnings, isEmpty);
      undoStack.undo();
      await tester.pumpAndSettle();
      expect(find.text('Missing command name'), findsOneWidget);
      expect((auto.nodes.single as ExternalCommandAutoNode).commandName, '');
      expect(tester.widget<TextField>(field).controller!.text, '');
      undoStack.redo();
      await tester.pumpAndSettle();
      expect(tester.widget<TextField>(field).controller!.text, 'Run Intake');
      await tester.enterText(field, '   ');
      await tester.testTextInput.receiveAction(TextInputAction.done);
      await tester.pumpAndSettle();
      expect(find.text('Missing command name'), findsOneWidget);
      expect(auto.diagnostics.configurationWarnings, hasLength(1));
      await tester.enterText(field, 'Stop Intake');
      FocusManager.instance.primaryFocus?.unfocus();
      await tester.pumpAndSettle();
      expect(
        (auto.nodes.single as ExternalCommandAutoNode).commandName,
        'Stop Intake',
      );
      final delayField = find.descendant(
        of: find.byKey(ValueKey('autoPreviewDelay-$id')),
        matching: find.byType(TextField),
      );
      double delay() =>
          (auto.nodes.single as ExternalCommandAutoNode).previewDelaySeconds;
      expect(delay(), 0);
      await tester.enterText(delayField, '1.375');
      await tester.testTextInput.receiveAction(TextInputAction.done);
      await tester.pumpAndSettle();
      expect(delay(), 1.375);

      for (final invalid in ['-1', 'NaN', 'Infinity', 'seconds']) {
        await tester.enterText(delayField, invalid);
        FocusManager.instance.primaryFocus?.unfocus();
        await tester.pumpAndSettle();
        expect(delay(), 1.375);
        expect(tester.widget<TextField>(delayField).controller!.text, '1.375');
      }
      undoStack.undo();
      await tester.pumpAndSettle();
      expect(delay(), 0);
      expect(tester.widget<TextField>(delayField).controller!.text, '0.0');
      undoStack.redo();
      await tester.pumpAndSettle();
      expect(delay(), 1.375);
      expect(tester.widget<TextField>(delayField).controller!.text, '1.375');
      await tester.tap(find.byKey(ValueKey('autoDeleteNode-$id')));
      await tester.pumpAndSettle();
      expect(auto.nodes, isEmpty);
      undoStack.undo();
      await tester.pumpAndSettle();
      expect(
        (auto.nodes.single as ExternalCommandAutoNode).commandName,
        'Stop Intake',
      );
      expect(delay(), 1.375);
      expect(tester.takeException(), isNull);
    },
  );

  testWidgets('command condition edits preserve the hidden preview distance', (
    tester,
  ) async {
    await tester.binding.setSurfaceSize(const Size(1000, 800));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    final source = ExternalCommandAutoNode(
      commandName: 'Intake',
      editorPosition: const Offset(40, 40),
    );
    final target = PathAutoNode(
      pathName: 'Score',
      editorPosition: const Offset(40, 400),
    );
    final branch = AutoBranch(
      sourceId: source.id,
      targetId: target.id,
      transition: ConditionTransition(
        conditionName: 'loaded',
        previewDistanceMeters: 2.5,
      ),
    );
    final auto = PathPlannerAuto(
      name: 'Test',
      nodes: [source, target],
      branches: [branch],
      autoDir: '/autos',
      fs: MemoryFileSystem(),
    );
    await tester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: AutoTree(
            auto: auto,
            allPathNames: const ['Score'],
            undoStack: ChangeStack(),
          ),
        ),
      ),
    );
    await tester.pumpAndSettle();
    await tester.tap(find.byKey(ValueKey('graphBranchBadge-${branch.id}')));
    await tester.pumpAndSettle();
    expect(
      find.byKey(const ValueKey('autoConditionPreviewDistance')),
      findsNothing,
    );
    await tester.enterText(
      find.byKey(const ValueKey('autoConditionName')),
      'ready',
    );
    await tester.testTextInput.receiveAction(TextInputAction.done);
    await tester.pumpAndSettle();
    final edited = auto.branches.single.transition as ConditionTransition;
    expect(edited.conditionName, 'ready');
    expect(edited.previewDistanceMeters, 2.5);
  });

  testWidgets(
    'auto node and branch events use inline pickers and undoable string lists',
    (tester) async {
      await tester.binding.setSurfaceSize(const Size(1280, 1000));
      addTearDown(() => tester.binding.setSurfaceSize(null));
      ProjectEventRegistry.clear();
      final source = PathAutoNode(
        pathName: 'First',
        editorPosition: const Offset(100, 0),
      );
      final target = PathAutoNode(
        pathName: 'Second',
        editorPosition: const Offset(100, 450),
      );
      final branch = AutoBranch(
        sourceId: source.id,
        targetId: target.id,
        transition: const FinishedTransition(),
      );
      final auto = PathPlannerAuto(
        name: 'Test',
        nodes: [source, target],
        branches: [branch],
        autoDir: '/autos',
        fs: MemoryFileSystem(),
      );
      final undo = ChangeStack();
      await tester.pumpWidget(
        MaterialApp(
          home: Scaffold(
            body: AutoTree(
              auto: auto,
              allPathNames: const ['First', 'Second'],
              undoStack: undo,
            ),
          ),
        ),
      );
      await tester.pumpAndSettle();
      final section = find.byKey(ValueKey('autoNodeEvents-${source.id}'));
      final connection = find.byType(BranchEventChips);
      final mouse = await tester.createGesture(kind: PointerDeviceKind.mouse);
      await mouse.addPointer(location: Offset.zero);
      addTearDown(mouse.removePointer);
      for (final scope in [section, connection]) {
        await mouse.moveTo(tester.getCenter(scope));
        await tester.pumpAndSettle();
        await tester.tap(
          find.descendant(of: scope, matching: find.byIcon(Icons.add_rounded)),
        );
        await tester.pumpAndSettle();
        await tester.enterText(find.byType(TextField).last, '  Intake  ');
        await tester.pumpAndSettle();
        final create = find.text('Create “Intake”');
        await tester.tap(
          create.evaluate().isNotEmpty ? create : find.text('Intake').last,
        );
        await tester.pumpAndSettle();
        expect(
          find.descendant(of: scope, matching: find.text('Intake')),
          findsOneWidget,
        );
        final events = scope == section
            ? auto.nodes.first.events
            : auto.branches.first.events;
        expect(events, ['Intake']);
        expect(find.byType(Slider), findsNothing);
        undo.undo();
        await tester.pumpAndSettle();
        expect(
          scope == section
              ? auto.nodes.first.events
              : auto.branches.first.events,
          isEmpty,
        );
        undo.redo();
        await tester.pumpAndSettle();
        expect(
          scope == section
              ? auto.nodes.first.events
              : auto.branches.first.events,
          ['Intake'],
        );
        await tester.tap(
          find.descendant(
            of: scope,
            matching: find.byIcon(Icons.close_rounded),
          ),
        );
        await tester.pumpAndSettle();
        expect(
          scope == section
              ? auto.nodes.first.events
              : auto.branches.first.events,
          isEmpty,
        );
      }
      expect(tester.takeException(), isNull);
    },
  );

  testWidgets('shows an empty graph and a disabled zero-time seekbar', (
    tester,
  ) async {
    await tester.binding.setSurfaceSize(const Size(1280, 720));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    SharedPreferences.setMockInitialValues({PrefsKeys.treeOnRight: true});
    final prefs = await SharedPreferences.getInstance();
    final fs = MemoryFileSystem();
    final path = path_model.Path.defaultPath(
      name: 'testPath',
      pathDir: '/paths',
      fs: fs,
    );
    final auto = PathPlannerAuto.defaultAuto(
      name: 'testAuto',
      autoDir: '/autos',
      fs: fs,
    );

    await tester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: SplitAutoEditor(
            prefs: prefs,
            auto: auto,
            allPaths: [path],
            allPathNames: [path.name],
            fieldImage: FieldImage.defaultField,
            undoStack: ChangeStack(),
          ),
        ),
      ),
    );
    await tester.pump();

    expect(find.byType(AutoTree), findsOneWidget);
    expect(
      tester
          .widget<VisualGraphEditor>(find.byType(VisualGraphEditor))
          .fitToContentOnInitialLayout,
      isTrue,
    );
    expect(find.byKey(const ValueKey('autoEmptyGraph')), findsOneWidget);
    final painter = tester
        .widgetList<CustomPaint>(find.byType(CustomPaint))
        .map((paint) => paint.painter)
        .whereType<PathPainter>()
        .single;
    expect(painter.paintPaths, isEmpty);
    expect(painter.showEventMarkers, isFalse);
    final seekbar = tester.widget<PreviewSeekbar>(find.byType(PreviewSeekbar));
    expect(seekbar.enabled, isFalse);
    expect(seekbar.totalPathTime, 0);
    expect(tester.widget<Slider>(find.byType(Slider)).onChanged, isNull);
    expect(find.textContaining('Simulated Driving Time'), findsNothing);
  });

  testWidgets('adds a path node transactionally and supports undo', (
    tester,
  ) async {
    await tester.binding.setSurfaceSize(const Size(1280, 720));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    SharedPreferences.setMockInitialValues({PrefsKeys.treeOnRight: true});
    final prefs = await SharedPreferences.getInstance();
    final fs = MemoryFileSystem();
    final path = path_model.Path.defaultPath(
      name: 'testPath',
      pathDir: '/paths',
      fs: fs,
    );
    final auto = PathPlannerAuto.defaultAuto(
      name: 'testAuto',
      autoDir: '/autos',
      fs: fs,
    );
    final undoStack = ChangeStack();

    await tester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: SplitAutoEditor(
            prefs: prefs,
            auto: auto,
            allPaths: [path],
            allPathNames: [path.name],
            fieldImage: FieldImage.defaultField,
            undoStack: undoStack,
            onAutoChanged: () {
              auto.initializeStartingPoseFromPaths([path]);
            },
          ),
        ),
      ),
    );
    await tester.pump();

    await tester.tap(find.byKey(const ValueKey('autoAddPathNode')));
    await tester.pumpAndSettle();
    expect(find.text('Select Path'), findsOneWidget);
    await tester.tap(find.byKey(const ValueKey('autoChoosePath-testPath')));
    await tester.pumpAndSettle();

    expect(auto.nodes, hasLength(1));
    expect((auto.nodes.single as PathAutoNode).pathName, path.name);
    expect(auto.startingPoseInitialized, isTrue);
    expect(
      auto.startingPose.translation,
      path.rootNodes.single.waypoint.position,
    );
    expect(undoStack.canUndo, isTrue);
    final painter = tester
        .widgetList<CustomPaint>(find.byType(CustomPaint))
        .map((paint) => paint.painter)
        .whereType<PathPainter>()
        .single;
    expect(painter.paintPaths, hasLength(1));
    expect(painter.paintPaths.single.occurrenceId, auto.nodes.single.id);

    undoStack.undo();
    await tester.pump();
    expect(auto.nodes, isEmpty);
    expect(auto.startingPoseInitialized, isFalse);
    expect(auto.startingPose.translation, const Translation2d());

    undoStack.redo();
    await tester.pump();
    expect(auto.nodes, hasLength(1));
    expect(auto.startingPoseInitialized, isTrue);
  });

  testWidgets('hover filters duplicate path occurrences by auto-node ID', (
    tester,
  ) async {
    await tester.binding.setSurfaceSize(const Size(1400, 800));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    SharedPreferences.setMockInitialValues({PrefsKeys.treeOnRight: true});
    final prefs = await SharedPreferences.getInstance();
    final fs = MemoryFileSystem();
    final path = path_model.Path.defaultPath(
      name: 'reusedPath',
      pathDir: '/paths',
      fs: fs,
    );
    final first = PathAutoNode(
      pathName: path.name,
      editorPosition: const Offset(20, 40),
    );
    final second = PathAutoNode(
      pathName: path.name,
      editorPosition: const Offset(340, 40),
    );
    final third = PathAutoNode(
      pathName: path.name,
      editorPosition: const Offset(340, 280),
    );
    final auto = PathPlannerAuto(
      name: 'testAuto',
      // Deliberately not topologically ordered. A later-painted predecessor
      // must not cover the hovered occurrence when both reference this path.
      nodes: [second, first, third],
      branches: [
        AutoBranch(
          sourceId: first.id,
          targetId: second.id,
          transition: const FinishedTransition(),
        ),
        AutoBranch(
          sourceId: second.id,
          targetId: third.id,
          transition: const FinishedTransition(),
        ),
      ],
      autoDir: '/autos',
      fs: fs,
    );

    await tester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: SplitAutoEditor(
            prefs: prefs,
            auto: auto,
            allPaths: [path],
            allPathNames: [path.name],
            fieldImage: FieldImage.defaultField,
            undoStack: ChangeStack(),
          ),
        ),
      ),
    );
    await tester.pump();

    PathPainter painter() => tester
        .widgetList<CustomPaint>(find.byType(CustomPaint))
        .map((paint) => paint.painter)
        .whereType<PathPainter>()
        .single;

    expect(painter().paintPaths.map((occurrence) => occurrence.occurrenceId), [
      second.id,
      first.id,
      third.id,
    ]);

    final mouse = await tester.createGesture(kind: PointerDeviceKind.mouse);
    await mouse.addPointer();
    await mouse.moveTo(
      tester.getCenter(find.byKey(ValueKey('autoNode-${second.id}'))),
    );
    await tester.pump();

    expect(painter().paintPaths.map((occurrence) => occurrence.occurrenceId), [
      first.id,
      second.id,
    ]);
    expect(painter().hoveredOccurrenceId, second.id);
  });

  testWidgets('edits parallel branch transitions independently with undo', (
    tester,
  ) async {
    await tester.binding.setSurfaceSize(const Size(1000, 800));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    final fs = MemoryFileSystem();
    final source = PathAutoNode(
      pathName: 'firstPath',
      editorPosition: const Offset(40, 40),
    );
    final target = PathAutoNode(
      pathName: 'secondPath',
      editorPosition: const Offset(40, 330),
    );
    final finished = AutoBranch(
      sourceId: source.id,
      targetId: target.id,
      transition: const FinishedTransition(),
    );
    final conditional = AutoBranch(
      sourceId: source.id,
      targetId: target.id,
      transition: ConditionTransition(),
    );
    final auto = PathPlannerAuto(
      name: 'testAuto',
      nodes: [source, target],
      branches: [finished, conditional],
      autoDir: '/autos',
      fs: fs,
    );
    final undoStack = ChangeStack();

    await tester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: AutoTree(
            auto: auto,
            allPathNames: const ['firstPath', 'secondPath'],
            undoStack: undoStack,
          ),
        ),
      ),
    );
    await tester.pump();

    expect(
      find.byKey(ValueKey('graphBranchBadge-${finished.id}')),
      findsOneWidget,
    );
    expect(
      find.byKey(ValueKey('graphBranchBadge-${conditional.id}')),
      findsOneWidget,
    );

    await tester.tap(
      find.byKey(ValueKey('graphBranchBadge-${conditional.id}')),
    );
    await tester.pumpAndSettle();
    expect(find.text('Branch Transition'), findsOneWidget);
    final segmented = tester.widget<SegmentedButton<dynamic>>(
      find.byWidgetPredicate((widget) => widget is SegmentedButton),
    );
    expect(segmented.segments.first.enabled, isFalse);

    await tester.enterText(
      find.byKey(const ValueKey('autoConditionName')),
      'has-note',
    );
    await tester.enterText(
      find.byKey(const ValueKey('autoConditionPreviewDistance')),
      '0.6',
    );
    await tester.tap(find.byKey(const ValueKey('autoSaveTransition')));
    await tester.pumpAndSettle();

    final edited = auto.branches.singleWhere(
      (branch) => branch.id == conditional.id,
    );
    expect(
      (edited.transition as ConditionTransition).conditionName,
      'has-note',
    );
    expect(
      (edited.transition as ConditionTransition).previewDistanceMeters,
      0.6,
    );
    expect(undoStack.canUndo, isTrue);

    undoStack.undo();
    await tester.pump();
    final restored = auto.branches.singleWhere(
      (branch) => branch.id == conditional.id,
    );
    expect((restored.transition as ConditionTransition).conditionName, isNull);
  });

  testWidgets('drags the auto starting position as one undoable change', (
    tester,
  ) async {
    await tester.binding.setSurfaceSize(const Size(1280, 720));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    SharedPreferences.setMockInitialValues({
      PrefsKeys.treeOnRight: true,
      PrefsKeys.robotWidth: 0.9,
      PrefsKeys.robotLength: 0.9,
      PrefsKeys.snapToGuidelines: false,
    });
    final prefs = await SharedPreferences.getInstance();
    final fs = MemoryFileSystem();
    final path = path_model.Path.defaultPath(
      name: 'testPath',
      pathDir: '/paths',
      fs: fs,
    );
    final originalPose = Pose2d(
      path.rootNodes.single.waypoint.position,
      const Rotation2d(),
    );
    final node = PathAutoNode(
      pathName: path.name,
      editorPosition: const Offset(20, 20),
    );
    final auto = PathPlannerAuto(
      name: 'testAuto',
      nodes: [node],
      startingPose: originalPose,
      startingPoseInitialized: true,
      autoDir: '/autos',
      fs: fs,
    );
    final undoStack = ChangeStack();
    final fieldImage = FieldImage.official(OfficialField.chargedUp);

    await tester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: SplitAutoEditor(
            prefs: prefs,
            auto: auto,
            allPaths: [path],
            allPathNames: [path.name],
            fieldImage: fieldImage,
            undoStack: undoStack,
          ),
        ),
      ),
    );
    await tester.pump();

    final start =
        PathPainterUtil.pointToPixelOffset(
          originalPose.translation,
          PathPainter.scale,
          fieldImage,
        ) +
        tester.getTopLeft(find.byKey(const ValueKey('autoFieldGesture')));
    final meterPixels = PathPainterUtil.metersToPixels(
      1,
      PathPainter.scale,
      fieldImage,
    );
    final gesture = await tester.startGesture(
      start,
      kind: PointerDeviceKind.mouse,
    );
    await tester.pump();
    for (var step = 0; step < 10; step++) {
      await gesture.moveBy(Offset(meterPixels / 10, 0));
      await tester.pump();
    }
    await gesture.up();
    await tester.pump();

    expect(auto.startingPose.x, closeTo(originalPose.x + 1, 0.05));
    expect(auto.startingPose.y, closeTo(originalPose.y, 0.05));
    expect(undoStack.canUndo, isTrue);

    undoStack.undo();
    await tester.pump();
    expect(auto.startingPose.translation, originalPose.translation);
    expect(auto.startingPoseInitialized, true);
  });
}
