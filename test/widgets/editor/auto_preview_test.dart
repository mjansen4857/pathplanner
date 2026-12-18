import 'dart:async';

import 'package:file/memory.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/auto/pathplanner_auto.dart';
import 'package:pathplanner/pages/auto_editor_page.dart';
import 'package:pathplanner/path/path.dart' as path_model;
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/dialogs/simulation_export_dialog.dart';
import 'package:pathplanner/widgets/editor/path_painter.dart';
import 'package:pathplanner/widgets/editor/preview_seekbar.dart';
import 'package:pathplanner/widgets/editor/split_auto_editor.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';
import 'package:undo/undo.dart';

/// Capture the actual time the field painter uses to draw each preview robot.
class _RecordingRoute extends PathSimulationResult {
  double? lastPaintedTime;

  _RecordingRoute(double duration)
    : super([
        for (final t in [0.0, duration])
          PathSimulationSample(
            timeSeconds: t,
            state: PathSimulationState.atRest(
              Pose2d(Translation2d(t, 1), const Rotation2d()),
            ),
          ),
      ]);

  @override
  PathSimulationSample sampleAt(double timeSeconds) {
    lastPaintedTime = timeSeconds;
    return super.sampleAt(timeSeconds);
  }
}

void main() {
  Finder preview(String id) => find.byKey(ValueKey('autoPreviewNode-$id'));

  Future<void> showEditor(
    WidgetTester tester,
    Future<List<PathSimulationResult>> Function(Set<String>) simulate, {
    ChangeStack? undoStack,
    VoidCallback? onAutoChanged,
  }) async {
    await tester.binding.setSurfaceSize(const Size(1600, 900));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    SharedPreferences.setMockInitialValues({});
    final prefs = await SharedPreferences.getInstance();
    final fs = MemoryFileSystem();
    final path = path_model.Path.defaultPath(pathDir: '/paths', fs: fs);
    final auto = PathPlannerAuto(
      name: 'Preview',
      autoDir: '/autos',
      fs: fs,
      nodes: [
        PathAutoNode(
          id: 'start',
          pathName: path.name,
          editorPosition: Offset.zero,
        ),
        ExternalCommandAutoNode(
          id: 'other',
          commandName: 'Intake',
          editorPosition: const Offset(360, 0),
        ),
        PathAutoNode(
          id: 'left',
          pathName: path.name,
          editorPosition: const Offset(0, 320),
        ),
        PathAutoNode(
          id: 'right',
          pathName: path.name,
          editorPosition: const Offset(360, 320),
        ),
      ],
      branches: [
        AutoBranch(sourceId: 'start', targetId: 'left'),
        AutoBranch(sourceId: 'start', targetId: 'right'),
      ],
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
            undoStack: undoStack ?? ChangeStack(),
            onAutoChanged: onAutoChanged,
            simulateAuto: (
              auto,
              paths,
              selectedIds,
              config, {
              required choreoTrajectories,
            }) => simulate(selectedIds),
          ),
        ),
      ),
    );
    await tester.pumpAndSettle();
  }

  testWidgets('auto export uses all selected preview routes together', (
    tester,
  ) async {
    final routes = [_RecordingRoute(4), _RecordingRoute(6)];
    final pending = Completer<List<PathSimulationResult>>();
    await showEditor(
      tester,
      (ids) => ids.length == 3 ? pending.future : Future.value(const []),
    );
    final export = find.byKey(const ValueKey('exportSimulationButton'));
    IconButton exportButton() => tester.widget(export);
    expect(exportButton().onPressed, isNull);
    expect(exportButton().tooltip, contains('eye'));
    for (final id in ['start', 'left', 'right']) {
      await tester.tap(preview(id));
      await tester.pump();
      await tester.pump();
      expect(exportButton().onPressed, isNull);
    }
    pending.complete(routes);
    await tester.pump();
    expect(exportButton().tooltip, 'Export Image');
    await tester.tap(export);
    await tester.pump();
    final dialog = tester.widget<SimulationExportDialog>(
      find.byType(SimulationExportDialog),
    );
    expect(dialog.name, 'Preview');
    expect(dialog.routes, routes);
  });

  testWidgets('auto export fits alongside warnings in a narrow graph', (
    tester,
  ) async {
    await showEditor(tester, (_) async => const []);
    await tester.tap(find.byKey(const ValueKey('autoAddExternalCommandNode')));
    await tester.pump();
    await tester.binding.setSurfaceSize(const Size(640, 360));
    await tester.pump();
    final export = find.byKey(const ValueKey('exportSimulationButton'));
    final swap = find.widgetWithIcon(IconButton, Icons.swap_horiz);
    for (final rightSide in [true, false]) {
      expect(find.byKey(const ValueKey('autoGraphWarnings')), findsOneWidget);
      expect(tester.getRect(export).right, tester.getRect(swap).left);
      expect(tester.getCenter(export).dx > 320, rightSide);
      expect(tester.takeException(), isNull);
      await tester.tap(swap);
      await tester.pump();
    }
  });

  testWidgets(
    'card controls follow selection and ignore results after clearing',
    (tester) async {
      final requests = <Set<String>>[];
      final pending = <Completer<List<PathSimulationResult>>>[];
      final undoStack = ChangeStack();
      var edits = 0;
      await showEditor(
        tester,
        (ids) {
          requests.add(ids);
          pending.add(Completer<List<PathSimulationResult>>());
          return pending.last.future;
        },
        undoStack: undoStack,
        onAutoChanged: () => edits++,
      );
      IconButton button(String id) => tester.widget(preview(id));
      PreviewSeekbar seekbar() => tester.widget(find.byType(PreviewSeekbar));
      expect(requests, isEmpty);
      for (final id in ['start', 'other', 'left', 'right']) {
        final card = find.byKey(ValueKey('autoNode-$id'));
        final title = find
            .descendant(
              of: card,
              matching: find.text(id == 'other' ? 'External Command' : 'Path'),
            )
            .first;
        expect(
          tester.getRect(preview(id)).right,
          lessThanOrEqualTo(tester.getRect(title).left),
        );
        expect(
          find.descendant(of: card, matching: find.byIcon(Icons.route_rounded)),
          id == 'other' ? findsOneWidget : findsNothing,
        );
        expect(button(id).isSelected, isFalse);
        expect(
          find.descendant(
            of: preview(id),
            matching: find.byIcon(Icons.visibility_off),
          ),
          findsOneWidget,
        );
      }
      expect(button('start').onPressed, isNotNull);
      expect(button('other').onPressed, isNotNull);
      expect(button('left').onPressed, isNull);
      expect(button('right').onPressed, isNull);
      await tester.tap(preview('start'));
      await tester.pump();
      expect(button('start').isSelected, isTrue);
      expect(
        find.descendant(
          of: preview('start'),
          matching: find.byIcon(Icons.visibility),
        ),
        findsOneWidget,
      );
      expect(button('other').onPressed, isNull);
      expect(button('left').onPressed, isNotNull);
      await tester.tap(preview('left'));
      await tester.pump();
      expect(button('left').isSelected, isTrue);
      expect(requests, [
        {'start'},
        {'start', 'left'},
      ]);
      await tester.tap(preview('start'));
      await tester.pump();
      expect(button('left').isSelected, isFalse);
      expect(button('left').onPressed, isNull);
      expect(button('other').onPressed, isNotNull);
      for (final request in pending.reversed) {
        request.complete([_RecordingRoute(2)]);
        await tester.pump();
      }
      expect(seekbar().enabled, isFalse);
      expect(seekbar().totalPathTime, 0);
      expect(seekbar().previewController.isAnimating, isFalse);
      expect(undoStack.canUndo, isTrue);
      expect(edits, 3);
    },
  );

  testWidgets(
    'Choreo selection draws a line and reopens with recorded timing',
    (tester) async {
      await tester.binding.setSurfaceSize(const Size(1600, 900));
      addTearDown(() => tester.binding.setSurfaceSize(null));
      SharedPreferences.setMockInitialValues({});
      final prefs = await SharedPreferences.getInstance();
      final fs = MemoryFileSystem();
      final auto = PathPlannerAuto(
        name: 'Drive',
        autoDir: '/deploy/pathplanner/autos',
        fs: fs,
        nodes: [
          ExternalCommandAutoNode(
            id: 'drive',
            commandName: 'Collect',
            editorPosition: Offset.zero,
            previewDelaySeconds: 8,
          ),
        ],
      );
      PathPainter painter() => tester
          .widgetList<CustomPaint>(find.byType(CustomPaint))
          .map((paint) => paint.painter)
          .whereType<PathPainter>()
          .single;
      Future<void> showAuto(PathPlannerAuto auto) => tester.pumpWidget(
        MaterialApp(
          home: AutoEditorPage(
            prefs: prefs,
            auto: auto,
            allPaths: const [],
            allPathNames: const [],
            fieldImage: FieldImage.defaultField,
            onRenamed: (_) {},
            undoStack: ChangeStack(),
            shortcuts: false,
          ),
        ),
      );
      await showAuto(auto);
      await tester.pumpAndSettle();
      expect(painter().choreoTrajectories, isEmpty);
      fs.file('/deploy/choreo/Collect.traj')
        ..createSync(recursive: true)
        ..writeAsStringSync('''{"trajectory":{"samples":[
        {"t":0,"x":-2,"y":1,"heading":0},
        {"t":0.25,"x":0,"y":2,"heading":1},
        {"t":3.5,"x":3,"y":3,"heading":2}
      ]}}''');
      await tester.tap(find.byKey(const ValueKey('autoChoreoPreview-drive')));
      await tester.pumpAndSettle();
      await tester.tap(
        find.byKey(const ValueKey('autoChooseChoreo-Collect.traj')),
      );
      await tester.pumpAndSettle();
      expect(painter().choreoTrajectories['drive']!.samples, hasLength(3));
      expect(painter().simulations, isEmpty);
      await tester.tap(preview('drive'));
      await tester.pump();
      final restored = (await PathPlannerAuto.loadAllAutosInDir(
        auto.autoDir,
        fs,
      )).single;
      expect(restored.choreoTrajectoryNames, {'Collect.traj'});
      expect(restored.nodes.single.previewEnabled, isTrue);
      await showAuto(restored);
      await tester.pump();
      final seekbar = tester.widget<PreviewSeekbar>(
        find.byType(PreviewSeekbar),
      );
      expect(seekbar.totalPathTime, 3.5);
      expect(seekbar.previewController.isAnimating, isTrue);
      expect(
        painter().simulations.single.sampleAt(0.25).pose.translation,
        const Translation2d(0, 2),
      );
      expect(painter().choreoTrajectories.keys, ['drive']);
    },
  );

  testWidgets('saves preview toggles and command delays and reopens playback', (
    tester,
  ) async {
    await tester.binding.setSurfaceSize(const Size(1600, 900));
    addTearDown(() => tester.binding.setSurfaceSize(null));
    SharedPreferences.setMockInitialValues({});
    final prefs = await SharedPreferences.getInstance();
    final fs = MemoryFileSystem();
    final auto = PathPlannerAuto(
      name: 'Saved preview',
      autoDir: '/autos',
      fs: fs,
      nodes: [
        ExternalCommandAutoNode(
          id: 'start',
          commandName: 'Intake',
          editorPosition: Offset.zero,
        ),
        ExternalCommandAutoNode(
          id: 'child',
          commandName: 'Score',
          editorPosition: const Offset(0, 320),
        ),
      ],
      branches: [AutoBranch(sourceId: 'start', targetId: 'child')],
    );
    final undo = ChangeStack();
    await tester.pumpWidget(
      MaterialApp(
        home: AutoEditorPage(
          prefs: prefs,
          auto: auto,
          allPaths: const [],
          allPathNames: const [],
          fieldImage: FieldImage.defaultField,
          onRenamed: (_) {},
          undoStack: undo,
          shortcuts: false,
        ),
      ),
    );
    await tester.pumpAndSettle();
    final delay = find.descendant(
      of: find.byKey(const ValueKey('autoPreviewDelay-child')),
      matching: find.byType(TextField),
    );
    await tester.enterText(delay, '1.25');
    await tester.testTextInput.receiveAction(TextInputAction.done);
    await tester.pump();
    for (final id in ['start', 'child', 'start']) {
      await tester.tap(preview(id));
      await tester.pump();
    }
    Future<PathPlannerAuto> reload() async =>
        (await PathPlannerAuto.loadAllAutosInDir('/autos', fs)).single;
    expect(
      (await reload()).nodes.every((node) => !node.previewEnabled),
      isTrue,
    );
    undo.undo();
    await tester.pump();
    final restored = await reload();
    expect(restored.nodes.every((node) => node.previewEnabled), isTrue);
    expect(
      (restored.nodes.last as ExternalCommandAutoNode).previewDelaySeconds,
      1.25,
    );

    Set<String>? restoredSelection;
    await tester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: SplitAutoEditor(
            prefs: prefs,
            auto: restored,
            allPaths: const [],
            allPathNames: const [],
            fieldImage: FieldImage.defaultField,
            undoStack: ChangeStack(),
            simulateAuto:
                (
                  auto,
                  paths,
                  selected,
                  config, {
                  required choreoTrajectories,
                }) async {
                  restoredSelection = selected;
                  return [
                    _RecordingRoute(
                      (auto.nodes.last as ExternalCommandAutoNode)
                          .previewDelaySeconds,
                    ),
                  ];
                },
          ),
        ),
      ),
    );
    await tester.pump();
    expect(restoredSelection, {'start', 'child'});
    for (final id in restoredSelection!) {
      expect(tester.widget<IconButton>(preview(id)).isSelected, isTrue);
    }
    final seekbar = tester.widget<PreviewSeekbar>(find.byType(PreviewSeekbar));
    expect(seekbar.totalPathTime, 1.25);
    expect(seekbar.previewController.isAnimating, isTrue);
  });

  testWidgets(
    'branched previews share a playhead and preserve paused seconds',
    (tester) async {
      final short = _RecordingRoute(2);
      final long = _RecordingRoute(8);
      await showEditor(tester, (ids) async {
        return ids.length == 3 ? [short, long] : [_RecordingRoute(4)];
      });
      for (final id in ['start', 'left', 'right']) {
        await tester.tap(preview(id));
        await tester.pump();
        await tester.pump();
      }
      PreviewSeekbar seekbar() => tester.widget(find.byType(PreviewSeekbar));
      expect(seekbar().totalPathTime, 8);
      expect(find.text('2.00 s'), findsOneWidget);
      expect(find.text('8.00 s'), findsOneWidget);
      expect(seekbar().previewController.isAnimating, isTrue);
      await tester.pump(const Duration(seconds: 3));
      expect(short.lastPaintedTime, 2);
      expect(long.lastPaintedTime, closeTo(3, 0.01));
      await tester.tap(find.byTooltip('Pause'));
      await tester.pump();
      final slider = tester.widget<Slider>(find.byType(Slider));
      slider.onChanged!(0.3125);
      await tester.pump();
      await tester.tap(preview('left'));
      await tester.pump();
      await tester.pump();
      expect(seekbar().totalPathTime, 4);
      expect(find.text('8.00 s'), findsNothing);
      expect(seekbar().previewController.isAnimating, isFalse);
      expect(find.text('2.50'), findsOneWidget);
      await tester.tap(find.byTooltip('Play'));
      await tester.pump();
      expect(seekbar().previewController.isAnimating, isTrue);
      await tester.tap(find.byTooltip('Restart'));
      await tester.pump();
      expect(seekbar().previewController.value, 0);
      expect(seekbar().previewController.isAnimating, isTrue);
    },
  );
}
