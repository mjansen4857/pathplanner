import 'dart:async';
import 'dart:math';
import 'dart:ui' as ui;

import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/util/path_painter_util.dart';
import 'package:pathplanner/widgets/editor/preview_route_color.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';

/// A snapshot of the editor simulation shared by the export dialog and files.
class SimulationRenderer {
  final FieldImage _field;
  final List<PathSimulationResult> _routes;
  final RobotOutline _robot;
  final List<Color> _colors;
  final Color _outlineColor;
  final Color _fieldBackground;
  final double durationSeconds;

  Future<void>? _preparation;
  ui.Image? _still;
  ui.Image? _animationBackground;
  bool _disposed = false;

  SimulationRenderer({
    required FieldImage fieldImage,
    required List<PathSimulationResult> routes,
    required SharedPreferences prefs,
    required ColorScheme colorScheme,
  }) : _field = fieldImage,
       _routes = List.unmodifiable(routes),
       _robot = RobotOutline.fromPrefs(prefs),
       _colors = [
         for (var i = 0; i < routes.length; i++)
           previewRouteColor(colorScheme, i),
       ],
       _outlineColor = colorScheme.surfaceContainer.withAlpha(190),
       _fieldBackground = colorScheme.surface,
       durationSeconds = routes.fold(
         0.0,
         (longest, route) => max(longest, route.totalTimeSeconds),
       );

  Size get stillSize => _field.defaultSize;
  late final Size animationSize = Size(
    max(1.0, (stillSize.aspectRatio * 720).roundToDouble()),
    720,
  );

  /// Resolve the same asset or custom file as the editor. Cache both layers
  /// at their final pixel sizes so switching formats needs no more decoding.
  Future<void> prepare() => _preparation ??= _prepare();

  Future<void> _prepare() async {
    if (_disposed) return;
    final stream = _field.image.image.resolve(ImageConfiguration.empty);
    final decoded = Completer<ImageInfo>();
    final listener = ImageStreamListener(
      (info, _) => decoded.complete(info),
      onError: decoded.completeError,
    );
    stream.addListener(listener);
    final info = await decoded.future.whenComplete(
      () => stream.removeListener(listener),
    );
    try {
      if (_disposed) return;
      _still = await _rasterize(stillSize, (canvas) {
        _paintFieldAndRoutes(canvas, info.image, stillSize);
        _paintRobots(canvas, stillSize, null);
      });
      if (_disposed || durationSeconds == 0) return;
      _animationBackground = await _rasterize(
        animationSize,
        (canvas) => _paintFieldAndRoutes(canvas, info.image, animationSize),
      );
    } finally {
      info.dispose();
      // The dialog can close while a picture is being rasterized.
      if (_disposed) dispose();
    }
  }

  void _paintFieldAndRoutes(Canvas canvas, ui.Image field, Size size) {
    // The field artwork uses transparency for the carpet. Keep the editor's
    // contrast even when the exported image is opened on a white page.
    canvas.drawColor(_fieldBackground, BlendMode.src);
    canvas.save();
    if (_field.rotate180) {
      canvas.translate(size.width, size.height);
      canvas.scale(-1, -1);
    }
    canvas.drawImageRect(
      field,
      Rect.fromLTWH(0, 0, field.width.toDouble(), field.height.toDouble()),
      Offset.zero & size,
      Paint()..filterQuality = FilterQuality.medium,
    );
    canvas.restore();

    canvas.save();
    final scale = _alignField(canvas, size);
    for (final (index, route) in _routes.indexed) {
      PathPainterUtil.paintTrace(
        canvas,
        route,
        _colors[index].withAlpha(150),
        scale,
        _field,
      );
    }
    canvas.restore();
  }

  // Center the origin after pixel rounding. The editor paints two-pixel
  // strokes, so draw in logical pixels to keep them legible at either size.
  double _alignField(Canvas canvas, Size size) {
    final scale = size.height / stillSize.height;
    final pixelRatio = max(1.0, size.width / 1000);
    canvas.translate((size.width - stillSize.width * scale) / 2, 0);
    canvas.scale(pixelRatio);
    return scale / pixelRatio;
  }

  void _paintRobots(Canvas canvas, Size size, double? timeSeconds) {
    final scale = _alignField(canvas, size);
    for (final (index, route) in _routes.indexed) {
      void draw(PathSimulationSample sample, Color color) => _robot
          .paintSimulation(canvas, sample, _field, scale, color, _outlineColor);

      if (timeSeconds == null) {
        final start = route.samples.first;
        final end = route.samples.last;
        draw(start, Colors.green);
        if (end.pose.translation != start.pose.translation ||
            end.pose.rotation != start.pose.rotation) {
          draw(end, Colors.red);
        }
      } else {
        // sampleAt holds each shorter route at its last pose.
        draw(route.sampleAt(timeSeconds), _colors[index]);
      }
    }
  }

  /// Paint the still or a frame at [timeSeconds] scaled to the preview area.
  /// Call [prepare] before painting.
  void paint(Canvas canvas, Size size, {double? timeSeconds}) {
    final layer = timeSeconds == null ? _still : _animationBackground;
    if (layer == null || size.isEmpty) return;
    final output = timeSeconds == null ? stillSize : animationSize;
    final scale = min(size.width / output.width, size.height / output.height);
    final rect = Alignment.center.inscribe(output * scale, Offset.zero & size);

    canvas.save();
    canvas.clipRect(rect);
    canvas.translate(rect.left, rect.top);
    canvas.scale(scale);
    canvas.drawImage(
      layer,
      Offset.zero,
      Paint()
        ..filterQuality = scale < 1 ? FilterQuality.medium : FilterQuality.none,
    );
    if (timeSeconds != null) _paintRobots(canvas, output, timeSeconds);
    canvas.restore();
  }

  /// The caller owns the returned image and must dispose it after encoding.
  Future<ui.Image> render({double? timeSeconds}) async {
    await prepare();
    if (_disposed) throw StateError('The simulation renderer was disposed.');
    if (timeSeconds == null) return _still!.clone();
    if (_animationBackground == null) {
      throw StateError('The simulation has no animation duration.');
    }
    return _rasterize(
      animationSize,
      (canvas) => paint(canvas, animationSize, timeSeconds: timeSeconds),
    );
  }

  static Future<ui.Image> _rasterize(
    Size size,
    void Function(Canvas) draw,
  ) async {
    final recorder = ui.PictureRecorder();
    draw(Canvas(recorder));
    final picture = recorder.endRecording();
    try {
      return await picture.toImage(size.width.toInt(), size.height.toInt());
    } finally {
      picture.dispose();
    }
  }

  void dispose() {
    _disposed = true;
    _still?.dispose();
    _still = null;
    _animationBackground?.dispose();
    _animationBackground = null;
  }
}
