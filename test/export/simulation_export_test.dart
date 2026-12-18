import 'dart:io';
import 'dart:ui' as ui;

import 'package:flutter_test/flutter_test.dart';
import 'package:image/image.dart' as image;
import 'package:material_ui/material_ui.dart';
import 'package:path/path.dart' as path;
import 'package:pathplanner/export/simulation_export.dart';
import 'package:pathplanner/export/simulation_renderer.dart';
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';

void main() {
  TestWidgetsFlutterBinding.ensureInitialized();
  late FieldImage field;
  late Directory output;
  late SimulationRenderer renderer;

  setUpAll(() async {
    final directory = await Directory.systemTemp.createTemp('test_field');
    addTearDown(() => directory.delete(recursive: true));
    final file = File(path.join(directory.path, 'Practice_20.png'));
    final background = image.Image(width: 100, height: 200)
      ..clear(image.ColorRgb8(255, 255, 255));
    await file.writeAsBytes(image.encodePng(background));
    field = FieldImage.custom(file);
  });

  setUp(() async {
    output = await Directory.systemTemp.createTemp('test_export');
    addTearDown(() => output.delete(recursive: true));
    SharedPreferences.setMockInitialValues({
      PrefsKeys.robotWidth: 1.0,
      PrefsKeys.robotLength: 1.0,
    });
    renderer = SimulationRenderer(
      fieldImage: field,
      prefs: await SharedPreferences.getInstance(),
      colorScheme: const ColorScheme.light(primary: Color(0xffff0000)),
      routes: [
        PathSimulationResult([
          for (final (time, x) in [(0.0, -1.5), (0.1, 1.5)])
            PathSimulationSample(
              timeSeconds: time,
              state: PathSimulationState.atRest(
                Pose2d(Translation2d(x, 0), const Rotation2d()),
              ),
            ),
        ]),
      ],
    );
    addTearDown(renderer.dispose);
  });

  Future<void> save(
    File file,
    SimulationExportFormat format, {
    void Function(double)? progress,
  }) => saveSimulation(
    renderer: renderer,
    format: format,
    destination: file.path,
    onProgress: progress ?? (_) {},
  );

  Future<void> expectOnly(FileSystemEntity destination) async {
    expect(await output.list().map((entry) => entry.path).toList(), [
      destination.path,
    ]);
  }

  test('PNG replaces an existing file at native field size', () async {
    final file = File(path.join(output.path, 'My path.PNG'));
    await file.writeAsString('old export');
    await save(file, SimulationExportFormat.png);
    await expectOnly(file);

    final still = image.decodePng(await file.readAsBytes())!;
    expect((still.width, still.height), (100, 200));
    // At 20 px/m, the top bumper edge is 10 px above the trace.
    Color bumper(int x) {
      final pixel = still.getPixel(x, 90);
      return Color.fromARGB(
        255,
        pixel.r.toInt(),
        pixel.g.toInt(),
        pixel.b.toInt(),
      );
    }

    expect(bumper(20).toARGB32(), Colors.green.toARGB32());
    expect(bumper(80).toARGB32(), Colors.red.toARGB32());
    expect(still.getPixel(50, 90).g, 255);
    expect(still.getPixel(50, 100).g, lessThan(255));
  });

  test(
    'WebP plays the rendered motion at 720 pixels high and 30 fps',
    () async {
      final file = File(path.join(output.path, 'My auto.webp'));
      final progress = <double>[];
      await save(file, SimulationExportFormat.webp, progress: progress.add);
      await expectOnly(file);
      expect(progress, contains(inExclusiveRange(0, 1)));
      expect(progress.last, 1);

      final codec = await ui.instantiateImageCodec(await file.readAsBytes());
      addTearDown(codec.dispose);
      expect(codec.repetitionCount, -1);
      expect(codec.frameCount, 3);
      var elapsed = Duration.zero;
      // The bumper moves one meter (72 pixels) per frame.
      for (final position in [72, 144, 216]) {
        final frame = await codec.getNextFrame();
        try {
          expect((frame.image.width, frame.image.height), (360, 720));
          elapsed += frame.duration;
          final pixels = await frame.image.toByteData();
          for (final x in [72, 144, 216]) {
            expect(
              pixels!.getUint32((324 * 360 + x) * 4),
              x == position ? 0xff0000ff : 0xffffffff,
              reason:
                  'Only the current outline should be visible at x = $position',
            );
          }
        } finally {
          frame.image.dispose();
        }
      }
      expect(elapsed, const Duration(milliseconds: 100));
    },
  );

  test('a mismatched extension leaves the destination untouched', () async {
    final file = File(path.join(output.path, 'previous.webp'));
    await file.writeAsString('keep');
    await expectLater(
      save(file, SimulationExportFormat.png),
      throwsFormatException,
    );
    expect(await file.readAsString(), 'keep');
    await expectOnly(file);
  });

  test('a failed frame keeps the previous export intact', () async {
    final file = File(path.join(output.path, 'previous.webp'));
    await file.writeAsString('keep');
    await expectLater(
      save(
        file,
        SimulationExportFormat.webp,
        progress: (value) {
          if (value > 0) renderer.dispose();
        },
      ),
      throwsStateError,
    );
    expect(await file.readAsString(), 'keep');
    await expectOnly(file);
  });

  test('failed replacement cleans up the staging directory', () async {
    final target = Directory(path.join(output.path, 'existing.png'));
    await target.create();
    final sentinel = File(path.join(target.path, 'keep'));
    await sentinel.writeAsString('intact');
    await expectLater(
      save(File(target.path), SimulationExportFormat.png),
      throwsA(isA<FileSystemException>()),
    );
    expect(await sentinel.readAsString(), 'intact');
    await expectOnly(target);
  });
}
