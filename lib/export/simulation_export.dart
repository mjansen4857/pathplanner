import 'dart:io';
import 'dart:typed_data';
import 'dart:ui' as ui;

import 'package:path/path.dart' as path;
import 'package:pathplanner/export/simulation_renderer.dart';
import 'package:pathplanner/export/webp_encoder.dart';

enum SimulationExportFormat { png, webp }

/// Finish encoding before touching the destination. A failed write must not
/// leave a partial image or truncate a previous export.
Future<void> saveSimulation({
  required SimulationRenderer renderer,
  required SimulationExportFormat format,
  required String destination,
  required void Function(double) onProgress,
}) async {
  final suffix = '.${format.name}';
  final file = File(destination);
  if (!destination.toLowerCase().endsWith(suffix)) {
    throw FormatException('Choose a file name ending in $suffix.');
  }

  Future<Uint8List> render({double? time}) async {
    final image = await renderer.render(timeSeconds: time);
    try {
      final bytes = await image.toByteData(
        format: time == null
            ? ui.ImageByteFormat.png
            : ui.ImageByteFormat.rawStraightRgba,
      );
      if (bytes == null) throw StateError('Unable to read the rendered image.');
      return Uint8List.sublistView(bytes);
    } finally {
      image.dispose();
    }
  }

  final data = switch (format) {
    SimulationExportFormat.png => await render(),
    SimulationExportFormat.webp => await encodeWebp(
      width: renderer.animationSize.width.toInt(),
      height: renderer.animationSize.height.toInt(),
      durationSeconds: renderer.durationSeconds,
      renderFrame: (time) => render(time: time),
      onProgress: onProgress,
    ),
  };
  final staging = await file.parent.createTemp('.pathplanner-');
  try {
    final temp = File(path.join(staging.path, 'export$suffix'));
    await temp.writeAsBytes(data, flush: true);
    await temp.rename(destination);
  } finally {
    await staging.delete(recursive: true);
  }
}
