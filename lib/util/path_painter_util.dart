import 'dart:convert';
import 'dart:math';

import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/robot_features/feature.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';

class RobotOutline {
  final Size size;
  final Translation2d bumperOffset;
  final List<Feature> features = [];
  late final List<Translation2d> _locations;

  RobotOutline.fromPrefs(SharedPreferences prefs)
    : size = Size(
        prefs.getDouble(PrefsKeys.robotWidth) ?? Defaults.robotWidth,
        prefs.getDouble(PrefsKeys.robotLength) ?? Defaults.robotLength,
      ),
      bumperOffset = Translation2d(
        prefs.getDouble(PrefsKeys.bumperOffsetX) ?? Defaults.bumperOffsetX,
        prefs.getDouble(PrefsKeys.bumperOffsetY) ?? Defaults.bumperOffsetY,
      ) {
    _locations = [
      Translation2d(
        prefs.getDouble(PrefsKeys.flModuleX) ?? Defaults.flModuleX,
        prefs.getDouble(PrefsKeys.flModuleY) ?? Defaults.flModuleY,
      ),
      Translation2d(
        prefs.getDouble(PrefsKeys.frModuleX) ?? Defaults.frModuleX,
        prefs.getDouble(PrefsKeys.frModuleY) ?? Defaults.frModuleY,
      ),
      Translation2d(
        prefs.getDouble(PrefsKeys.blModuleX) ?? Defaults.blModuleX,
        prefs.getDouble(PrefsKeys.blModuleY) ?? Defaults.blModuleY,
      ),
      Translation2d(
        prefs.getDouble(PrefsKeys.brModuleX) ?? Defaults.brModuleX,
        prefs.getDouble(PrefsKeys.brModuleY) ?? Defaults.brModuleY,
      ),
    ];
    for (final featureJson
        in prefs.getStringList(PrefsKeys.robotFeatures) ??
            Defaults.robotFeatures) {
      try {
        final feature = Feature.fromJson(jsonDecode(featureJson));
        if (feature != null) features.add(feature);
      } catch (_) {
        // Ignore malformed optional features in both the editor and exports.
      }
    }
  }

  void paintSimulation(
    Canvas canvas,
    PathSimulationSample sample,
    FieldImage fieldImage,
    double scale,
    Color color,
    Color outlineColor, {
    bool showDetails = false,
  }) {
    final moduleCount = min(_locations.length, sample.moduleStates.length);
    final modulePoses = <Pose2d>[
      for (var index = 0; index < moduleCount; index++)
        Pose2d(
          sample.pose.translation +
              _locations[index].rotateBy(sample.pose.rotation),
          sample.pose.rotation + sample.moduleStates[index].angle,
        ),
    ];
    PathPainterUtil.paintRobotModules(
      modulePoses,
      fieldImage,
      scale,
      canvas,
      color,
    );
    PathPainterUtil.paintRobotOutline(
      sample.pose,
      fieldImage,
      size,
      bumperOffset,
      scale,
      canvas,
      color,
      outlineColor,
      features,
      showDetails: showDetails,
    );
  }
}

class PathPainterUtil {
  static void paintTrace(
    Canvas canvas,
    PathSimulationResult route,
    Color color,
    double scale,
    FieldImage fieldImage, {
    bool skipChoreo = false,
  }) {
    Offset point(Pose2d pose) =>
        pointToPixelOffset(pose.translation, scale, fieldImage);

    Path? trace;
    var drawing = false;
    for (final sample in route.samples) {
      final before = sample.stateBeforeJump;
      if (drawing) {
        final end = point(before?.pose ?? sample.pose);
        trace!.lineTo(end.dx, end.dy);
      }
      // The editor draws recordings separately from simulated segments.
      if (skipChoreo && sample.isChoreo) {
        drawing = false;
        continue;
      }
      if (!drawing || before != null) {
        final position = point(sample.pose);
        trace ??= Path();
        trace.moveTo(position.dx, position.dy);
      }
      drawing = true;
    }
    if (trace == null) return;
    canvas.drawPath(
      trace,
      Paint()
        ..style = PaintingStyle.stroke
        ..strokeWidth = 2
        ..strokeCap = StrokeCap.round
        ..strokeJoin = StrokeJoin.round
        ..color = color,
    );
  }

  static void paintRobotModules(
    List<Pose2d> modulePoses,
    FieldImage fieldImage,
    double scale,
    Canvas canvas,
    Color color,
  ) {
    paintRobotModulesPixels(
      [
        for (Pose2d m in modulePoses)
          PathPainterUtil.pointToPixelOffset(m.translation, scale, fieldImage),
      ],
      [for (Pose2d m in modulePoses) m.rotation.radians.toDouble()],
      PathPainterUtil.uiPointSizeToPixels(25, scale, fieldImage),
      PathPainterUtil.uiPointSizeToPixels(12, scale, fieldImage),
      1.0,
      canvas,
      color,
    );
  }

  static void paintRobotModulesPixels(
    List<Offset> modulePositionsPixels,
    List<double> moduleRotationsRadians,
    double lengthPixels,
    double witdthPixels,
    double borderRadiusPixels,
    Canvas canvas,
    Color color,
  ) {
    assert(modulePositionsPixels.length == moduleRotationsRadians.length);
    var paint = Paint()
      ..style = PaintingStyle.fill
      ..color = color;

    for (int i = 0; i < modulePositionsPixels.length; i++) {
      Offset pos = modulePositionsPixels[i];

      canvas.save();
      canvas.translate(pos.dx, pos.dy);
      canvas.rotate(-moduleRotationsRadians[i]);
      canvas.translate(-pos.dx, -pos.dy);
      canvas.drawRRect(
        RRect.fromRectAndRadius(
          Rect.fromCenter(
            center: pos,
            width: lengthPixels,
            height: witdthPixels,
          ),
          Radius.circular(borderRadiusPixels),
        ),
        paint,
      );
      canvas.restore();
    }
  }

  static void paintRobotOutline(
    Pose2d pose,
    FieldImage fieldImage,
    Size robotSize,
    Translation2d bumperOffset,
    double scale,
    Canvas canvas,
    Color color,
    Color outlineColor,
    List<Feature> features, {
    bool showDetails = false,
  }) {
    Offset center = PathPainterUtil.pointToPixelOffset(
      pose.translation,
      scale,
      fieldImage,
    );

    double width = PathPainterUtil.metersToPixels(
      robotSize.width,
      scale,
      fieldImage,
    );
    double length = PathPainterUtil.metersToPixels(
      robotSize.height,
      scale,
      fieldImage,
    );

    canvas.save();
    canvas.translate(center.dx, center.dy);
    canvas.rotate(-pose.rotation.radians.toDouble());

    double pixelsPerMeter = PathPainterUtil.metersToPixels(
      1.0,
      scale,
      fieldImage,
    );
    for (Feature f in features) {
      f.draw(canvas, pixelsPerMeter, color);
    }

    canvas.restore();

    paintRobotOutlinePixels(
      center,
      pose.rotation.radians.toDouble(),
      Size(width, length),
      Offset(
        PathPainterUtil.metersToPixels(
          bumperOffset.x.toDouble(),
          scale,
          fieldImage,
        ),
        PathPainterUtil.metersToPixels(
          -bumperOffset.y.toDouble(),
          scale,
          fieldImage,
        ),
      ),
      PathPainterUtil.uiPointSizeToPixels(15, scale, fieldImage),
      2.0,
      PathPainterUtil.metersToPixels(0.075, scale, fieldImage),
      canvas,
      color,
      outlineColor,
    );

    if (showDetails) {
      String angleText = '${pose.rotation.degrees.toStringAsFixed(1)}°';
      String coordText =
          '(${pose.x.toStringAsFixed(2)}, ${pose.y.toStringAsFixed(2)})';
      String displayText = '$angleText\n$coordText';

      double textSize = min(width, length) * 0.175;

      TextPainter textPainter = TextPainter(
        textDirection: TextDirection.ltr,
        text: TextSpan(
          text: displayText,
          style: TextStyle(
            fontSize: textSize,
            color: color,
            fontWeight: FontWeight.bold,
          ),
        ),
      );
      textPainter.layout();

      Offset textPosition = center + Offset(-length * 0.4, -width * 0.2);

      canvas.save();

      canvas.translate(textPosition.dx, textPosition.dy);

      final bgRect = Rect.fromCenter(
        center: Offset(textPainter.width / 2, textPainter.height / 2),
        width: textPainter.width + 8,
        height: textPainter.height + 6,
      );
      canvas.drawRRect(
        RRect.fromRectAndRadius(bgRect, const Radius.circular(3)),
        Paint()..color = Colors.black.withAlpha(150),
      );

      TextPainter outlinePainter = TextPainter(
        textDirection: TextDirection.ltr,
        text: TextSpan(
          text: displayText,
          style: TextStyle(
            fontSize: textSize,
            foreground: Paint()
              ..style = PaintingStyle.stroke
              ..strokeWidth = 1.5
              ..color = Colors.black,
            fontWeight: FontWeight.bold,
          ),
        ),
      );
      outlinePainter.layout();
      outlinePainter.paint(canvas, Offset.zero);

      textPainter.paint(canvas, Offset.zero);

      canvas.restore();
    }
  }

  static void paintRobotOutlinePixels(
    Offset center,
    double rotationRadians,
    Size robotSizePixels,
    Offset bumperOffsetPixels,
    double dotRadiusPixels,
    double bumperStrokeWidth,
    double bumperRadiusPixels,
    Canvas canvas,
    Color color,
    Color outlineColor,
  ) {
    var paint = Paint()
      ..style = PaintingStyle.stroke
      ..color = color
      ..strokeWidth = bumperStrokeWidth;

    canvas.save();
    canvas.translate(center.dx, center.dy);
    canvas.rotate(-rotationRadians);
    canvas.translate(bumperOffsetPixels.dx, bumperOffsetPixels.dy);
    canvas.drawRRect(
      RRect.fromRectAndRadius(
        Rect.fromCenter(
          center: Offset.zero,
          width: robotSizePixels.height,
          height: robotSizePixels.width,
        ),
        Radius.circular(bumperRadiusPixels),
      ),
      paint,
    );

    Offset frontMiddle = Offset(robotSizePixels.height / 2, 0);

    // Draw the dot
    paint.style = PaintingStyle.fill;
    canvas.drawCircle(frontMiddle, dotRadiusPixels, paint);
    paint.style = PaintingStyle.stroke;
    paint.strokeWidth = 1;
    paint.color = outlineColor;
    canvas.drawCircle(frontMiddle, dotRadiusPixels, paint);

    canvas.restore();
  }

  static Offset pointToPixelOffset(
    Translation2d point,
    double scale,
    FieldImage fieldImage,
  ) {
    return Offset(
      fieldImage.defaultSize.width / 2 +
          point.x * fieldImage.pixelsPerMeter.toDouble(),
      fieldImage.defaultSize.height / 2 -
          point.y * fieldImage.pixelsPerMeter.toDouble(),
    ).scale(scale, scale);
  }

  static double xPixelsToMeters(
    double pixels,
    double scale,
    FieldImage fieldImage,
  ) {
    return ((pixels / scale) - fieldImage.defaultSize.width / 2) /
        fieldImage.pixelsPerMeter;
  }

  static double yPixelsToMeters(
    double pixels,
    double scale,
    FieldImage fieldImage,
  ) {
    return (fieldImage.defaultSize.height / 2 - pixels / scale) /
        fieldImage.pixelsPerMeter;
  }

  static double metersToPixels(
    double meters,
    double scale,
    FieldImage fieldImage,
  ) {
    return meters * fieldImage.pixelsPerMeter * scale;
  }

  static double uiPointSizeToPixels(
    double size,
    double scale,
    FieldImage fieldImage,
  ) {
    // 3240 = width of field image size is based on
    return size / 3240 * fieldImage.defaultSize.width * scale;
  }
}
