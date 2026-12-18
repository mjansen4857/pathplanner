import 'dart:io';

import 'package:file_selector_platform_interface/file_selector_platform_interface.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/dialogs/simulation_export_dialog.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';

class _FileSelector extends FileSelectorPlatform {
  FileSaveLocation? result;
  String? name;
  List<String>? extensions;

  @override
  Future<FileSaveLocation?> getSaveLocation({
    List<XTypeGroup>? acceptedTypeGroups,
    SaveDialogOptions options = const SaveDialogOptions(),
  }) async {
    name = options.suggestedName;
    extensions = acceptedTypeGroups!.single.extensions;
    return result;
  }
}

void main() {
  late _FileSelector selector;
  setUp(() {
    final original = FileSelectorPlatform.instance;
    selector = _FileSelector();
    FileSelectorPlatform.instance = selector;
    addTearDown(() => FileSelectorPlatform.instance = original);
    SharedPreferences.setMockInitialValues({});
  });

  // Rasterization and encoding run outside the fake clock.
  Future<void> pumpUntil(WidgetTester tester, bool Function() done) async {
    final clock = Stopwatch()..start();
    while (!done()) {
      if (clock.elapsed > const Duration(seconds: 15)) {
        fail('Timed out waiting for the export dialog.');
      }
      await tester.runAsync(
        () => Future<void>.delayed(const Duration(milliseconds: 10)),
      );
      await tester.pump(const Duration(milliseconds: 16));
    }
  }

  Future<void> openDialog(WidgetTester tester, {bool moving = true}) async {
    final prefs = await SharedPreferences.getInstance();
    final route = PathSimulationResult([
      for (final time in [0.0, if (moving) 2.0])
        PathSimulationSample(
          timeSeconds: time,
          state: PathSimulationState.atRest(
            Pose2d(Translation2d(time, 0), const Rotation2d()),
          ),
        ),
    ]);
    await tester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: Builder(
            builder: (context) => TextButton(
              onPressed: () => showSimulationExportDialog(
                context,
                name: 'Left Auto',
                fieldImage: FieldImage.defaultField,
                routes: [route],
                prefs: prefs,
              ),
              child: const Text('Open'),
            ),
          ),
        ),
      ),
    );
    await tester.tap(find.text('Open'));
    await tester.pump();
    await pumpUntil(
      tester,
      () => !tester.any(find.byType(CircularProgressIndicator)),
    );
    await tester.pumpAndSettle();
    expect(find.text('Could not load the field preview.'), findsNothing);
  }

  testWidgets(
    'preview switches format and canceling the picker keeps the dialog open',
    (tester) async {
      await tester.binding.setSurfaceSize(const Size(640, 360));
      addTearDown(() => tester.binding.setSurfaceSize(null));
      await openDialog(tester);
      expect(find.textContaining('3508 × 1814'), findsOneWidget);
      await tester.tap(find.text('Save'));
      await tester.pumpAndSettle();
      expect(selector.name, 'Left Auto.png');
      expect(selector.extensions, ['png']);
      expect(find.byType(SimulationExportDialog), findsOneWidget);

      await tester.tap(find.text('Animation'));
      await tester.pump();
      await tester.pump(const Duration(milliseconds: 250));
      expect(find.textContaining('1392 × 720'), findsOneWidget);
      expect(find.textContaining('30 fps'), findsOneWidget);
      await tester.tap(find.text('Save'));
      await tester.pump();
      expect(selector.name, 'Left Auto.webp');
      expect(selector.extensions, ['webp']);
      await tester.tap(find.text('Cancel'));
      await tester.pumpAndSettle();
      expect(find.byType(SimulationExportDialog), findsNothing);
      expect(tester.takeException(), isNull);
    },
  );

  testWidgets(
    'canceling encoding preserves the destination and allows a new save',
    (tester) async {
      final directory = Directory.systemTemp.createTempSync(
        'simulation-dialog',
      );
      addTearDown(() => directory.deleteSync(recursive: true));
      final file = File('${directory.path}/existing.webp')
        ..writeAsStringSync('keep');
      selector.result = FileSaveLocation(file.path);
      await openDialog(tester);
      await tester.tap(find.text('Animation'));
      await tester.pump();
      await tester.tap(find.text('Save'));
      await tester.pump();
      await pumpUntil(
        tester,
        () => tester.any(find.byType(LinearProgressIndicator)),
      );
      await tester.tap(find.text('Cancel'));
      await pumpUntil(tester, () => tester.any(find.text('Save')));
      expect(file.readAsStringSync(), 'keep');
      await tester.tap(find.text('Still image'));
      await tester.pumpAndSettle();
      selector.result = FileSaveLocation('${directory.path}/result');
      await tester.tap(find.text('Save'));
      await pumpUntil(
        tester,
        () => !tester.any(find.byType(SimulationExportDialog)),
      );
      final png = File('${directory.path}/result.png');
      expect(png.readAsBytesSync().take(4), [137, 80, 78, 71]);
    },
  );

  testWidgets('a single pose allows PNG and a bad file name can be retried', (
    tester,
  ) async {
    await openDialog(tester, moving: false);
    await tester.tap(find.text('Animation'));
    await tester.pumpAndSettle();
    expect(find.textContaining('PNG'), findsOneWidget);
    selector.result = const FileSaveLocation('incorrect.webp');
    await tester.tap(find.text('Save'));
    await tester.pumpAndSettle();
    expect(find.textContaining('ending in .png'), findsOneWidget);
    selector.result = null;
    await tester.tap(find.text('Save'));
    await tester.pumpAndSettle();
    expect(find.textContaining('ending in .png'), findsNothing);
    await tester.tap(find.text('Cancel'));
    await tester.pumpAndSettle();
    expect(tester.takeException(), isNull);
  });
}
