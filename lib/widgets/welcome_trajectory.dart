import 'dart:math' as math;
import 'dart:ui' as ui;

import 'package:material_ui/material_ui.dart';

/// A short, one-shot preview of a robot driving a planned route.
class WelcomeTrajectory extends StatelessWidget {
  final Animation<double> progress;

  const WelcomeTrajectory({super.key, required this.progress});

  @override
  Widget build(BuildContext context) {
    final colors = Theme.of(context).colorScheme;
    return IgnorePointer(
      child: CustomPaint(
        painter: _GridPainter(colors.onSurfaceVariant.withAlpha(35)),
        child: RepaintBoundary(
          child: CustomPaint(painter: _TrajectoryPainter(progress, colors)),
        ),
      ),
    );
  }
}

class _GridPainter extends CustomPainter {
  final Color color;

  const _GridPainter(this.color);

  @override
  void paint(Canvas canvas, Size size) {
    final dot = Paint()..color = color;
    final spacing = (size.shortestSide / 28).clamp(18.0, 28.0);
    for (double x = size.width / 2 % spacing; x < size.width; x += spacing) {
      for (
        double y = size.height / 2 % spacing;
        y < size.height;
        y += spacing
      ) {
        canvas.drawCircle(Offset(x, y), 0.9, dot);
      }
    }
  }

  @override
  bool shouldRepaint(_GridPainter oldDelegate) => oldDelegate.color != color;
}

class _TrajectoryPainter extends CustomPainter {
  final Animation<double> progress;
  final ColorScheme colors;

  _TrajectoryPainter(this.progress, this.colors) : super(repaint: progress);

  @override
  void paint(Canvas canvas, Size size) {
    if (size.isEmpty) return;
    final w = size.width;
    final h = size.height;
    final scale = math.min(w / 1280, h / 664).clamp(0.68, 1.3);
    final center = Offset(w / 2, h * (h < 440 ? 0.29 : 0.35));
    final start = Offset(w * 0.076, h * 0.76);
    final crest = Offset(w * 0.25, h * 0.22);
    final trough = Offset(w * 0.80, h * 0.71);
    final end = Offset(w * 0.924, h * 0.23);
    // Move the right-hand turn outwards on narrow windows to keep the
    // trajectory clear of the title and the project action.
    final bend = (w / 2 + 184).clamp(w * 0.66, w * 0.77);
    final path = Path()
      ..moveTo(start.dx, start.dy)
      ..cubicTo(w * 0.22, start.dy, w * 0.10, crest.dy, crest.dx, crest.dy)
      ..cubicTo(w * 0.35, crest.dy, w * 0.39, center.dy, center.dx, center.dy)
      ..cubicTo(
        bend,
        center.dy,
        bend - w * 0.02,
        trough.dy,
        trough.dx,
        trough.dy,
      )
      ..cubicTo(w * 0.92, trough.dy, w * 0.80, end.dy, end.dx, end.dy);
    final route = path.computeMetrics().first;
    final t = progress.value;
    final motion = const Interval(
      0.055,
      0.92,
      curve: Curves.easeInOut,
    ).transform(t);
    final distance = motion * route.length;
    final position = route.getTangentForOffset(distance)!;
    final line = Paint()
      ..style = PaintingStyle.stroke
      ..strokeCap = StrokeCap.round
      ..strokeWidth = 2 * scale
      ..color = colors.primary.withAlpha(105);
    final dash = 10 * scale;
    for (
      double d = (distance / dash).ceil() * dash;
      d < route.length;
      d += dash
    ) {
      canvas.drawPath(route.extractPath(d, d + 3 * scale), line);
    }

    final settle = const Interval(0.79, 1, curve: Curves.easeOut).transform(t);
    line.color = colors.primary.withAlpha((210 - settle * 90).round());
    canvas.drawPath(route.extractPath(0, distance), line);
    if (distance > 0 && settle < 1) {
      line
        ..strokeWidth = 3.5 * scale
        ..color = colors.primary.withValues(alpha: 1 - settle)
        ..shader = ui.Gradient.radial(position.position, 150 * scale, [
          colors.onSurface,
          colors.primary.withAlpha(0),
        ]);
      canvas.drawPath(
        route.extractPath(math.max(0, distance - 150 * scale), distance),
        line,
      );
    }

    final outline = Paint()
      ..style = PaintingStyle.stroke
      ..strokeWidth = 2 * scale
      ..color = colors.primary;
    final fill = Paint()..color = colors.surfaceContainerLowest;
    final pin = Paint()..color = colors.primary;
    for (final point in [start, crest, trough, end]) {
      final offset = point - position.position;
      if (offset.distance < 125 * scale && point != end) {
        final pulse = offset.distance / (125 * scale);
        canvas.drawCircle(
          point,
          (10 + 34 * pulse) * scale,
          Paint()
            ..color = colors.primary.withValues(alpha: 0.6 * (1 - pulse))
            ..style = PaintingStyle.stroke
            ..strokeWidth = 1.5 * scale,
        );
      }
      canvas.drawCircle(point, 7 * scale, fill);
      canvas.drawCircle(point, 7 * scale, outline);
      canvas.drawCircle(point, 2.5 * scale, pin);
    }

    canvas.save();
    canvas.translate(position.position.dx, position.position.dy);
    canvas.scale(scale);
    canvas.rotate(-position.angle);
    _drawRobot(canvas);
    canvas.restore();
  }

  void _drawRobot(Canvas canvas) {
    final bumper = RRect.fromRectAndRadius(
      const Rect.fromLTWH(-22, -22, 44, 44),
      const Radius.circular(7),
    );
    canvas.drawRRect(bumper, Paint()..color = colors.primaryContainer);
    canvas.drawRRect(
      bumper,
      Paint()
        ..color = colors.primary
        ..strokeWidth = 2.5
        ..style = PaintingStyle.stroke,
    );
    for (final x in [-13.0, 13.0]) {
      for (final y in [-13.0, 13.0]) {
        canvas.drawRRect(
          RRect.fromRectAndRadius(
            Rect.fromCenter(center: Offset(x, y), width: 10, height: 5),
            const Radius.circular(2),
          ),
          Paint()..color = colors.primary,
        );
      }
    }
    canvas.drawPath(
      Path()
        ..moveTo(10, 0)
        ..lineTo(-6, -7)
        ..lineTo(-3, 0)
        ..lineTo(-6, 7)
        ..close(),
      Paint()..color = colors.onPrimaryContainer,
    );
  }

  @override
  bool shouldRepaint(_TrajectoryPainter oldDelegate) =>
      oldDelegate.progress != progress || oldDelegate.colors != colors;
}
