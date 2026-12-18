import 'dart:convert';
import 'dart:io';
import 'dart:ui' as ui;

import 'package:flutter/services.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/export/simulation_renderer.dart';
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/robot_features/circle_feature.dart';
import 'package:pathplanner/robot_features/line_feature.dart';
import 'package:pathplanner/robot_features/rounded_rect_feature.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/editor/path_painter.dart';
import 'package:pathplanner/widgets/editor/preview_route_color.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';

void main() {
  TestWidgetsFlutterBinding.ensureInitialized();
  const scheme = ColorScheme.light(primary: Colors.blue);
  late SharedPreferences prefs;
  late FieldImage field;

  setUpAll(() async {
    // A white 20 by 10 meter field with a distinctive top left corner.
    final directory = await Directory.systemTemp.createTemp('export_test');
    addTearDown(() => directory.delete(recursive: true));
    final file = File('${directory.path}/Practice_40.png');
    final image = await _capture(800, 400, (canvas) {
      canvas.drawColor(Colors.white, BlendMode.src);
      canvas.drawRect(
        const Rect.fromLTWH(0, 0, 40, 40),
        Paint()..color = Colors.green,
      );
    });
    final png = await image.toByteData(format: ui.ImageByteFormat.png);
    image.dispose();
    await file.writeAsBytes(png!.buffer.asUint8List());
    field = FieldImage.custom(file);
  });

  setUp(() async {
    SharedPreferences.setMockInitialValues({
      PrefsKeys.showGrid: true,
      PrefsKeys.showRobotDetails: true,
      PrefsKeys.robotWidth: 1.0,
      PrefsKeys.robotLength: 1.5,
      PrefsKeys.bumperOffsetX: 0.25,
      PrefsKeys.flModuleX: 0.25,
      PrefsKeys.flModuleY: 0.25,
      PrefsKeys.robotFeatures: [
        'malformed',
        jsonEncode(
          LineFeature(
            name: 'Arm',
            start: const Translation2d(0.4, -0.25),
            end: const Translation2d(0.6, -0.25),
            strokeWidth: 0.1,
          ),
        ),
        jsonEncode(
          RoundedRectFeature(
            name: 'Shooter',
            center: const Translation2d(0.5, 0.25),
            filled: true,
          ),
        ),
        jsonEncode(
          CircleFeature(
            name: 'Intake',
            center: const Translation2d(0, 0.25),
            filled: true,
          ),
        ),
      ],
    });
    prefs = await SharedPreferences.getInstance();
  });

  SimulationRenderer renderer(
    List<PathSimulationResult> routes, {
    FieldImage? background,
  }) {
    final result = SimulationRenderer(
      fieldImage: background ?? field,
      routes: routes,
      prefs: prefs,
      colorScheme: scheme,
    );
    addTearDown(result.dispose);
    return result;
  }

  final short = PathSimulationResult(
    [_sample(0, -5, 1.5), _sample(3, -2, 1.5), _sample(6, 1, 1.5)],
    branchEventMarkers: const [
      PathBranchEventMarker(
        branchId: 'a',
        eventIndex: 0,
        name: 'Collect',
        timeSeconds: 3,
        pose: Pose2d(Translation2d(-2, 1.5), Rotation2d()),
      ),
    ],
  );
  final long = PathSimulationResult([
    _sample(0, -5, -1.5),
    _sample(9, 4, -1.5),
  ]);
  final first = scheme.primary.toARGB32();
  final second = previewRouteColor(scheme, 1).toARGB32();
  final startColor = Colors.green.toARGB32();
  final endColor = Colors.red.toARGB32();
  final white = Colors.white.toARGB32();

  test(
    'still preserves the configured outline only at the route endpoints',
    () async {
      final routes = [short, long];
      final export = renderer(routes);
      routes.clear();
      await prefs.setDouble(PrefsKeys.bumperOffsetX, 0);
      final editorScale = PathPainter.scale;
      final image = await export.render();
      expect((image.width, image.height), (800, 400));
      final pixel = await _pixels(image);
      expect(pixel(0, 0), Colors.green.toARGB32());
      expect(pixel(799, 399), white);
      expect(pixel(210, 120), startColor);
      expect(pixel(450, 120), endColor);
      expect(pixel(210, 240), startColor);
      expect(pixel(570, 240), endColor);
      expect(
        pixel(242, 140),
        startColor,
        reason: 'front dot with bumper offset',
      );
      expect(pixel(200, 130), startColor, reason: 'configured intake');
      for (final (x, color) in [(200, startColor), (440, endColor)]) {
        expect(pixel(x + 20, 150), color, reason: 'arm line');
        expect(pixel(x + 20, 130), color, reason: 'shooter rectangle');
        expect(pixel(x + 10, 130), color, reason: 'front left module');
        expect(pixel(x + 11, 151), color, reason: 'front right module');
        expect(pixel(x - 11, 129), color, reason: 'back left module');
        expect(pixel(x - 11, 151), color, reason: 'back right module');
      }
      expect(pixel(330, 120), white, reason: 'no intermediate robot');
      expect(pixel(320, 137), white, reason: 'no event diamond');
      expect(pixel(320, 140), isNot(white), reason: 'simulated trace');
      expect(pixel(320, 260), isNot(white));
      expect(
        pixel(320, 140),
        isNot(pixel(320, 260)),
        reason: 'distinct route colors',
      );
      expect(pixel(400, 200), white, reason: 'no grid');
      expect(PathPainter.scale, editorScale);
    },
  );

  test(
    'all robots share a clock and shorter routes hold their final pose',
    () async {
      final export = renderer([short, long]);
      expect(export.durationSeconds, 9);
      final image = await export.render(timeSeconds: 7.5);
      expect((image.width, image.height), (1440, 720));
      final pixel = await _pixels(image);
      expect(pixel(810, 216), first, reason: 'short route finished at 6 s');
      expect(
        pixel(918, 432),
        second,
        reason: 'long route interpolated at 7.5 s',
      );
      expect(pixel(810, 234), first, reason: 'stopped robot module');
      expect(pixel(918, 450), second, reason: 'moving robot module');
      expect(pixel(900, 450), second, reason: 'moving robot intake');
      expect(pixel(936, 486), second, reason: 'moving robot arm');
      expect(pixel(936, 450), second, reason: 'moving robot shooter');
      expect(pixel(378, 216), white, reason: 'no persistent start outline');
      expect(pixel(1026, 432), white, reason: 'no persistent end outline');
      expect(pixel(500, 252), isNot(white));
      expect(
        pixel(990, 468),
        isNot(white),
        reason: 'future trace stays visible',
      );

      final preview = await _pixels(
        await _capture(720, 360, (canvas) {
          export.paint(canvas, const Size(720, 360), timeSeconds: 7.5);
        }),
      );
      expect(preview(432, 126), first);
      expect(preview(486, 234), second);
      expect(preview(4, 4), Colors.green.toARGB32());
    },
  );

  test(
    'a Choreo jump leaves a gap and a wait preserves the recorded heading',
    () async {
      final export = renderer([
        PathSimulationResult([
          _sample(0, -6, 0),
          PathSimulationSample(
            timeSeconds: 2,
            isChoreo: true,
            stateBeforeJump: _sample(2, -2, 0).state,
            state: _sample(2, 2, 0, heading: 90).state,
          ),
          _sample(4, 6, 0, heading: 90),
          _sample(6, 6, 0, heading: 90),
        ]),
      ]);
      final still = await _pixels(await export.render());
      expect(still(240, 200), isNot(white));
      expect(still(400, 200), white);
      expect(still(560, 200), isNot(white));
      final frame = await _pixels(await export.render(timeSeconds: 5));
      expect(frame(1152, 288), first);
      expect(frame(720, 360), white);
      expect(frame(936, 360), isNot(white));
    },
  );

  test(
    'official artwork rotates 180 degrees, zero-duration poses support stills',
    () async {
      final export = renderer([
        PathSimulationResult([_sample(0, 0, 0)]),
      ], background: FieldImage.official(OfficialField.rebuilt));
      expect(export.stillSize, const Size(3508, 1814));
      expect(export.animationSize, const Size(1392, 720));
      final still = await _pixels(await export.render());
      final file = await rootBundle.load('images/field26.png');
      final source = await _pixels(
        await decodeImageFromList(file.buffer.asUint8List()),
      );
      // Compare asymmetrical field markings away from the centered robot.
      var markings = 0;
      for (var y = 0; y < 1814; y += 100) {
        for (var x = 0; x < 900; x += 100) {
          final rotated = source(3507 - x, 1813 - y);
          if (source(x, y) != rotated && rotated >> 24 == 255) {
            expect(still(x, y), rotated);
            markings++;
          }
        }
      }
      expect(markings, greaterThan(0));
      expect(still(0, 0), scheme.surface.toARGB32());
      expect(still(1804, 807), startColor);
      await expectLater(export.render(timeSeconds: 0), throwsStateError);
    },
  );

  test(
    'closing the preview during preparation releases the renderer',
    () async {
      final export = renderer([short]);
      final loading = export.prepare();
      export.dispose();
      await loading;
      await expectLater(export.render(), throwsStateError);
    },
  );
}

PathSimulationSample _sample(
  double time,
  double x,
  double y, {
  double heading = 0,
}) => PathSimulationSample(
  timeSeconds: time,
  state: PathSimulationState.atRest(
    Pose2d(Translation2d(x, y), Rotation2d.fromDegrees(heading)),
  ),
);

Future<ui.Image> _capture(
  int width,
  int height,
  void Function(Canvas) paint,
) async {
  final recorder = ui.PictureRecorder();
  paint(Canvas(recorder));
  final picture = recorder.endRecording();
  final image = await picture.toImage(width, height);
  picture.dispose();
  return image;
}

Future<int Function(int, int)> _pixels(ui.Image image) async {
  final width = image.width;
  final ByteData? data = await image.toByteData();
  image.dispose();
  return (x, y) {
    final rgba = data!.getUint32((y * width + x) * 4);
    return (rgba >> 8) | ((rgba & 0xff) << 24);
  };
}
