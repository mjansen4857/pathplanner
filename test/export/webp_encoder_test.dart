import 'dart:typed_data';
import 'dart:ui' as ui;

import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/export/webp_encoder.dart';

void main() {
  TestWidgetsFlutterBinding.ensureInitialized();

  test('WebP loops at 30 fps and preserves motion and waits', () async {
    const positions = [0, 1, 1, 1, 2, 3];
    final times = <double>[];
    final progress = <double>[];
    final bytes = await encodeWebp(
      width: 4,
      height: 2,
      durationSeconds: 0.2,
      renderFrame: (time) async {
        times.add(time);
        return _frame(positions[(time * 30).round()]);
      },
      onProgress: progress.add,
    );

    expect(times, [for (var i = 0; i < positions.length; i++) i / 30]);
    expect(progress, everyElement(inInclusiveRange(0, 1)));
    expect(progress, contains(inExclusiveRange(0, 1)));
    expect(progress, orderedEquals(progress.toList()..sort()));
    expect(progress.last, 1);
    expect(String.fromCharCodes(bytes, 8, 12), 'WEBP');

    final codec = await ui.instantiateImageCodec(bytes);
    addTearDown(codec.dispose);
    expect(codec.repetitionCount, -1);

    // Encoders may combine identical frames. Check what is visible at each
    // simulation tick, regardless of how many frames it stored for the wait.
    var tick = 0;
    var elapsed = Duration.zero;
    for (var i = 0; i < codec.frameCount; i++) {
      final frame = await codec.getNextFrame();
      try {
        expect(frame.image.width, 4);
        expect(frame.image.height, 2);
        expect(frame.duration, greaterThan(Duration.zero));
        final pixels = await frame.image.toByteData(
          format: ui.ImageByteFormat.rawStraightRgba,
        );
        elapsed += frame.duration;
        while (tick < positions.length &&
            (tick * 1000 / 30).round() < elapsed.inMilliseconds) {
          expect(
            Uint8List.sublistView(pixels!),
            _frame(positions[tick]),
            reason: 'Robot position at tick $tick',
          );
          tick++;
        }
        expect(elapsed.inMilliseconds, (tick * 1000 / 30).round());
      } finally {
        frame.image.dispose();
      }
    }
    expect(tick, positions.length);
    expect(elapsed, const Duration(milliseconds: 200));
  });

  test(
    'partial frames preserve pixels between distant moving robots',
    () async {
      // Flutter uses the first frame to determine whether the canvas can
      // contain transparency. Exercise both blending and alpha replacement.
      List<int> pixel(int i, int position) {
        if (position == 0 || (i == 3 && position == 51)) return [0, 0, 0, 0];
        if (position == 48 + i || position == 133 - i) {
          return [255, 255, 255, 255];
        }
        return [20, position, 100, 255];
      }

      final frames = [
        for (var i = 0; i < 4; i++)
          Uint8List.fromList([
            for (var j = 0; j < 15 * 10; j++) ...pixel(i, j),
          ]),
      ];
      final bytes = await encodeWebp(
        width: 15,
        height: 10,
        durationSeconds: 0.14,
        renderFrame: (time) async => frames[(time * 30).round()],
      );
      final codec = await ui.instantiateImageCodec(bytes);
      addTearDown(codec.dispose);
      var elapsed = Duration.zero;
      for (final expected in frames) {
        final frame = await codec.getNextFrame();
        try {
          final pixels = await frame.image.toByteData();
          expect(Uint8List.sublistView(pixels!), expected);
          elapsed += frame.duration;
        } finally {
          frame.image.dispose();
        }
      }
      expect(elapsed.inMilliseconds, 133);
    },
  );

  test('fractional durations keep 30 fps through the loop boundary', () async {
    final bytes = await encodeWebp(
      width: 4,
      height: 2,
      durationSeconds: 6.08,
      renderFrame: (time) async => _frame((time * 30).round() % 4),
    );
    final codec = await ui.instantiateImageCodec(bytes);
    addTearDown(codec.dispose);
    expect(codec.frameCount, 182);
    var elapsed = Duration.zero;
    for (var i = 0; i < codec.frameCount; i++) {
      final frame = await codec.getNextFrame();
      frame.image.dispose();
      expect(frame.duration.inMilliseconds, inInclusiveRange(33, 34));
      elapsed += frame.duration;
      expect(elapsed.inMilliseconds, ((i + 1) * 1000 / 30).round());
    }
  });

  test('invalid dimensions or duration fail before rendering', () async {
    for (final (width, height, duration) in [
      (0, 2, 1.0),
      (4, 16384, 1.0),
      (4, 2, 0.0),
      (4, 2, double.nan),
    ]) {
      await expectLater(
        encodeWebp(
          width: width,
          height: height,
          durationSeconds: duration,
          renderFrame: (_) async => fail('Unexpected frame request'),
        ),
        throwsArgumentError,
      );
    }
  });

  test('a failure while rendering a frame aborts the export', () async {
    final error = StateError('Rendering failed');
    var calls = 0;
    await expectLater(
      encodeWebp(
        width: 4,
        height: 2,
        durationSeconds: 1,
        renderFrame: (_) async {
          calls++;
          if (calls == 2) throw error;
          return _frame(0);
        },
      ),
      throwsA(same(error)),
    );
    expect(calls, 2);
  });

  test('rejects a truncated RGBA frame', () async {
    await expectLater(
      encodeWebp(
        width: 4,
        height: 2,
        durationSeconds: 1,
        renderFrame: (_) async => Uint8List(4 * 2 * 4 - 1),
      ),
      throwsArgumentError,
    );
  });
}

// A moving marker on an opaque blue background.
Uint8List _frame(int position) => Uint8List.fromList([
  for (var i = 0; i < 8; i++) ...[i == position ? 255 : 0, 0, 255, 255],
]);
