import 'package:file/memory.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/auto/pathplanner_auto.dart';
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/editor/tree_widgets/auto_tree.dart';
import 'package:undo/undo.dart';

void main() {
  late PathPlannerAuto auto;
  late ChangeStack undo;
  ExternalCommandAutoNode command() =>
      auto.nodes.single as ExternalCommandAutoNode;
  final picker = find.byKey(const ValueKey('autoChoreoPreview-command'));
  final delay = find.byKey(const ValueKey('autoPreviewDelay-command'));

  setUp(() {
    undo = ChangeStack();
    auto = PathPlannerAuto(
      name: 'Test',
      autoDir: '/deploy/pathplanner/autos',
      fs: MemoryFileSystem(),
      nodes: [
        ExternalCommandAutoNode(
          id: 'command',
          editorPosition: Offset.zero,
          commandName: 'Collect',
          previewDelaySeconds: 1.5,
        ),
      ],
    );
  });

  Future<void> showTree(
    WidgetTester tester,
    Map<String, PathSimulationResult> trajectories,
  ) async {
    await tester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: AutoTree(
            auto: auto,
            allPathNames: const [],
            undoStack: undo,
            choreoTrajectories: trajectories,
          ),
        ),
      ),
    );
    await tester.pumpAndSettle();
  }

  testWidgets(
    'choose, replace and clear Choreo without losing the command or delay',
    (tester) async {
      final trajectory = PathSimulationResult([
        for (final time in [0.0, 2.25])
          PathSimulationSample(
            timeSeconds: time,
            state: PathSimulationState.atRest(
              Pose2d(Translation2d(time, 0), const Rotation2d()),
            ),
          ),
      ]);
      const longName =
          'Test route with a very long filename that should truncate.traj';
      await showTree(tester, {'A.traj': trajectory, longName: trajectory});
      expect(delay, findsOneWidget);
      expect(
        find.descendant(of: picker, matching: find.byIcon(Icons.route_rounded)),
        findsOneWidget,
      );
      for (final name in ['A.traj', longName]) {
        await tester.tap(picker);
        await tester.pumpAndSettle();
        expect(
          find.text(
            'Preview only. PPLib will not automatically follow this trajectory.',
          ),
          findsOneWidget,
        );
        await tester.tap(find.byKey(ValueKey('autoChooseChoreo-$name')));
        await tester.pumpAndSettle();
        expect(command().choreoTrajectory, name);
        expect(command().commandName, 'Collect');
        expect(command().previewDelaySeconds, 1.5);
        expect(find.text(name), findsOneWidget);
        expect(find.text('Choreo preview'), findsOneWidget);
        expect(delay, findsNothing);
        expect(tester.takeException(), isNull);
      }
      await tester.tap(find.byTooltip('Clear Choreo preview'));
      await tester.pumpAndSettle();
      expect(command().choreoTrajectory, isNull);
      expect(delay, findsOneWidget);
      expect(find.text('1.5'), findsOneWidget);
      undo.undo();
      await tester.pumpAndSettle();
      expect(command().choreoTrajectory, longName);
      undo.undo();
      await tester.pumpAndSettle();
      expect(command().choreoTrajectory, 'A.traj');
      undo.redo();
      await tester.pumpAndSettle();
      expect(command().choreoTrajectory, longName);
    },
  );

  testWidgets('missing trajectory can be cleared even without any options', (
    tester,
  ) async {
    command().choreoTrajectory = 'Missing.traj';
    await showTree(tester, {});
    expect(find.text('Missing.traj'), findsOneWidget);
    expect(
      find.byTooltip(
        'Missing.traj is missing or invalid. Using the preview delay.',
      ),
      findsOneWidget,
    );
    await tester.tap(picker);
    await tester.pumpAndSettle();
    expect(find.textContaining('deploy/choreo'), findsOneWidget);
    await tester.tap(find.text('Cancel'));
    await tester.pumpAndSettle();
    expect(undo.canUndo, isFalse);
    expect(command().choreoTrajectory, 'Missing.traj');
    await tester.tap(find.byTooltip('Clear Choreo preview'));
    await tester.pumpAndSettle();
    expect(command().choreoTrajectory, isNull);
    expect(delay, findsOneWidget);
  });
}
