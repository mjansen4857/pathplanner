import 'dart:async';
import 'dart:isolate';
import 'dart:math';
import 'dart:typed_data';

import 'package:image/image.dart' as image;

// The high-level WebPEncoder requires all the full-size frames at once.
// Pin image in pubspec.yaml while its incremental building blocks are internal.
// ignore: implementation_imports
import 'package:image/src/formats/webp/vp8l_encoder.dart';
// ignore: implementation_imports
import 'package:image/src/formats/webp/webp_container.dart';

const _fps = 30;

/// Render straight RGBA frames on the UI isolate, at simulation time, only
/// when the encoder is ready for another frame.
Future<Uint8List> encodeWebp({
  required int width,
  required int height,
  required double durationSeconds,
  required Future<Uint8List> Function(double timeSeconds) renderFrame,
  void Function(double progress)? onProgress,
}) async {
  if (width <= 0 || height <= 0 || width > 16383 || height > 16383) {
    throw ArgumentError('Invalid WebP dimensions: $width × $height');
  }
  if (!durationSeconds.isFinite ||
      durationSeconds <= 0 ||
      durationSeconds * 1000 > 0x7fffffff) {
    throw ArgumentError.value(durationSeconds, 'durationSeconds');
  }
  final count = max(1, (durationSeconds * _fps).round());

  final requests = ReceivePort();

  Future<void> supplyFrames() async {
    var index = 0;
    await for (final port in requests.cast<SendPort>()) {
      try {
        onProgress?.call(index / count);
        final pixels = await renderFrame(index / _fps);
        if (pixels.length != width * height * 4) {
          throw ArgumentError('Expected a complete RGBA frame.');
        }
        port.send(TransferableTypedData.fromList([pixels]));
        index++;
      } catch (_) {
        // Let the worker release its buffers even if rendering failed.
        port.send(null);
        rethrow;
      }
    }
  }

  final result = _runEncoder(
    requests.sendPort,
    width,
    height,
    count,
  ).whenComplete(requests.close);
  await Future.wait<void>([result, supplyFrames()]);
  onProgress?.call(1);
  return result;
}

// Keep the closure passed to Isolate.run separate from the renderer and its
// unsendable Flutter resources.
Future<Uint8List> _runEncoder(
  SendPort requests,
  int width,
  int height,
  int count,
) => Isolate.run(() async {
  final frames = ReceivePort();
  final chunks = [
    WebPChunk(
      'VP8X',
      vp8xChunkData(
        vp8xFlags(
          hasIcc: false,
          hasAlpha: true,
          hasExif: false,
          hasXmp: false,
          hasAnimation: true,
        ),
        width,
        height,
      ),
    ),
    WebPChunk('ANIM', animChunkData(0, 0, 0, 0, 0)), // Infinite loop.
  ];
  try {
    Uint32List? previous;
    var index = 0;
    requests.send(frames.sendPort);
    await for (final frame in frames.cast<TransferableTypedData?>()) {
      if (frame == null) return Uint8List(0);
      final pixels = frame.materialize().asUint32List();
      // Round cumulative boundaries, including the loop boundary. Putting
      // leftover simulation time on the last frame causes a visible hitch.
      final start = (index * 1000 / _fps).round();
      index++;
      final end = (index * 1000 / _fps).round();
      chunks.add(_encodeFrame(pixels, previous, width, height, end - start));
      previous = pixels;
      if (index == count) break;
      requests.send(frames.sendPort);
    }
    return buildRiff(chunks);
  } finally {
    frames.close();
  }
});

/// Keep the field from the previous frame and replace only the rectangle
/// containing changed pixels. WebP frame origins are multiples of two.
WebPChunk _encodeFrame(
  Uint32List pixels,
  Uint32List? previous,
  int width,
  int height,
  int duration,
) {
  var left = 0, top = 0, right = width - 1, bottom = height - 1;
  var blend = previous != null;
  if (previous != null) {
    // Robots on different branches can be far apart. Reuse the old buffer
    // for a transparent patch so the field between them compresses cheaply.
    final rgba = Uint8List.view(pixels.buffer);
    left = width;
    top = height;
    right = bottom = 0;
    for (var i = 0; i < pixels.length; i++) {
      if (pixels[i] == previous[i]) {
        previous[i] = 0;
        continue;
      }
      previous[i] = pixels[i];
      if (rgba[4 * i + 3] != 255) blend = false;
      final x = i % width;
      final y = i ~/ width;
      left = min(left, x);
      top = min(top, y);
      right = max(right, x);
      bottom = y;
    }
    if (left == width) {
      // A one-pixel replacement keeps a stationary frame's exact duration.
      left = top = 0;
    }
    left &= ~1;
    top &= ~1;
  }

  final patch = image.Image.fromBytes(
    width: right - left + 1,
    height: bottom - top + 1,
    bytes: blend ? previous!.buffer : pixels.buffer,
    bytesOffset: (top * width + left) * 4,
    rowStride: width * 4,
    numChannels: 4,
  );
  return WebPChunk(
    'ANMF',
    anmfChunkData(
      x: left,
      y: top,
      width: patch.width,
      height: patch.height,
      duration: duration,
      clearToBackground: false,
      blend: blend,
      frame: [WebPChunk('VP8L', VP8LEncoder(exact: true).encodeVP8L(patch))],
    ),
  );
}
