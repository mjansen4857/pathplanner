import 'dart:collection';
import 'dart:convert';
import 'dart:math';

import 'package:fl_chart/fl_chart.dart';
import 'package:flutter/foundation.dart';
import 'package:material_ui/material_ui.dart';
import 'package:flutter_animate/flutter_animate.dart';
import 'package:pathplanner/robot_features/feature.dart';
import 'package:pathplanner/services/pplib_telemetry.dart';
import 'package:pathplanner/util/path_painter_util.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';

class TelemetryPage extends StatefulWidget {
  final FieldImage fieldImage;
  final PPLibTelemetry telemetry;
  final SharedPreferences prefs;

  const TelemetryPage({
    super.key,
    required this.fieldImage,
    required this.telemetry,
    required this.prefs,
  });

  @override
  State<TelemetryPage> createState() => _TelemetryPageState();
}

class _TelemetryPageState extends State<TelemetryPage> {
  bool _connected = false;
  final List<List<num>> _velData = [];
  final Queue<num> _xyErrorData = Queue();
  final Queue<num> _thetaErrorData = Queue();
  List<Pose2d>? _currentPath;
  Pose2d? _currentPose;
  Pose2d? _targetPose;
  late final Size _robotSize;
  late final Translation2d _bumperOffset;
  late bool _useSim;
  final List<Feature> _robotFeatures = [];

  bool _gotCurrentPose = false;
  bool _gotTargetPose = false;

  @override
  void initState() {
    super.initState();

    var width =
        widget.prefs.getDouble(PrefsKeys.robotWidth) ?? Defaults.robotWidth;
    var length =
        widget.prefs.getDouble(PrefsKeys.robotLength) ?? Defaults.robotLength;
    _robotSize = Size(width, length);

    _bumperOffset = Translation2d(
      widget.prefs.getDouble(PrefsKeys.bumperOffsetX) ?? Defaults.bumperOffsetX,
      widget.prefs.getDouble(PrefsKeys.bumperOffsetY) ?? Defaults.bumperOffsetY,
    );

    _useSim =
        widget.prefs.getBool(PrefsKeys.telemetryUseSim) ??
        Defaults.telemetryUseSim;

    for (String featureJson
        in widget.prefs.getStringList(PrefsKeys.robotFeatures) ??
            Defaults.robotFeatures) {
      try {
        _robotFeatures.add(Feature.fromJson(jsonDecode(featureJson))!);
      } catch (_) {
        // Ignore and skip loading this feature
      }
    }

    widget.telemetry.connectionStatusStream().listen((connected) {
      if (mounted) {
        setState(() {
          _connected = connected;
        });
      }
    });

    widget.telemetry.velocitiesStream().listen((vels) {
      if (mounted) {
        setState(() {
          _velData.add(vels);
          if (_velData.length > 150) {
            _velData.removeAt(0);
          }
        });
      }
    });

    widget.telemetry.currentPoseStream().listen((pose) {
      if (mounted) {
        setState(() {
          _currentPose = pose;
          _gotCurrentPose = _currentPose != null;
        });
        _calcError();
      }
    });

    widget.telemetry.targetPoseStream().listen((pose) {
      if (mounted) {
        setState(() {
          _targetPose = pose;
          _gotTargetPose = _targetPose != null;
        });
        _calcError();
      }
    });

    widget.telemetry.currentPathStream().listen((path) {
      if (mounted) {
        setState(() {
          _currentPath = path;
        });
      }
    });
  }

  void _calcError() {
    if (_gotCurrentPose && _gotTargetPose) {
      setState(() {
        num xyError = _currentPose!.translation.getDistance(
          _targetPose!.translation,
        );
        num thetaError =
            (_currentPose!.rotation - _targetPose!.rotation).radians;

        _xyErrorData.add(xyError);
        if (_xyErrorData.length > 150) {
          _xyErrorData.removeFirst();
        }

        _thetaErrorData.add(thetaError.abs());
        if (_thetaErrorData.length > 150) {
          _thetaErrorData.removeFirst();
        }

        _gotCurrentPose = false;
        _gotTargetPose = false;
      });
    }
  }

  double get _chooserWidth =>
      232 * max(1.0, MediaQuery.textScalerOf(context).scale(14) / 14);

  Widget _buildConnectionTip(IconData icon, String text) {
    final colors = Theme.of(context).colorScheme;
    return Padding(
      padding: const EdgeInsets.symmetric(vertical: 4),
      child: Row(
        children: [
          Icon(icon, size: 18, color: colors.onSurfaceVariant),
          const SizedBox(width: 10),
          Expanded(
            child: Text(
              text,
              style: TextStyle(fontSize: 14, color: colors.onSurfaceVariant),
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildConnectionStatus() {
    final colors = Theme.of(context).colorScheme;
    return Center(
      child: SingleChildScrollView(
        padding: const EdgeInsets.all(12),
        child: Container(
          width: 410,
          padding: const EdgeInsets.fromLTRB(22, 18, 22, 10),
          decoration: BoxDecoration(
            color: colors.surfaceContainerLow,
            borderRadius: BorderRadius.circular(12),
            border: Border.all(color: colors.outlineVariant.withAlpha(165)),
          ),
          child: Column(
            crossAxisAlignment: CrossAxisAlignment.start,
            children: [
              Row(
                children: [
                  const SizedBox.square(
                    dimension: 20,
                    child: CircularProgressIndicator(strokeWidth: 2.5),
                  ),
                  const SizedBox(width: 12),
                  Expanded(
                    child: Text(
                      _useSim
                          ? 'Attempting to connect to simulator...'
                          : 'Attempting to connect to robot...',
                      style: const TextStyle(
                        fontSize: 17,
                        fontWeight: FontWeight.w600,
                      ),
                    ),
                  ),
                ],
              ),
              const SizedBox(height: 16),
              const Text(
                'Please ensure that:',
                style: TextStyle(fontSize: 14, fontWeight: FontWeight.w500),
              ),
              const SizedBox(height: 4),
              if (_useSim)
                _buildConnectionTip(
                  Icons.computer_rounded,
                  'The simulator is running',
                )
              else ...[
                _buildConnectionTip(
                  Icons.power_settings_new_rounded,
                  'The robot is powered on',
                ),
                _buildConnectionTip(
                  Icons.wifi_rounded,
                  "You are connected to the robot's network",
                ),
                _buildConnectionTip(
                  Icons.code_rounded,
                  'The robot code is running',
                ),
              ],
              const SizedBox(height: 16),
              Text(
                'Current Server Address: ${widget.telemetry.getServerAddress()}',
                style: TextStyle(
                  fontSize: 13,
                  color: colors.onSurfaceVariant,
                  fontFeatures: const [FontFeature.tabularFigures()],
                ),
              ),
              const SizedBox(height: 4),
              Center(child: _buildSimChooser()),
            ],
          ),
        ),
      ),
    ).animate().fadeIn(duration: 250.ms, curve: Curves.easeInOut);
  }

  @override
  Widget build(BuildContext context) {
    if (!_connected) return _buildConnectionStatus();

    // Keep actual and commanded values consistent across both velocity plots.
    const actual = Color(0xFF67DAC1);
    const commanded = Color(0xFFFFC47C);
    const xyError = Color(0xFFFF9393);
    const thetaError = Color(0xFF82C8F9);
    return Column(
      children: [
        Expanded(
          flex: 7,
          child: LayoutBuilder(
            builder: (context, bounds) {
              // Leave room below the field if the chooser won't fit beside it.
              final aspectRatio = widget.fieldImage.defaultSize.aspectRatio;
              final fieldWidth = (bounds.maxHeight - 32) * aspectRatio;
              final spaceBeside = (bounds.maxWidth - fieldWidth) / 2;
              return Stack(
                children: [
                  Padding(
                    padding: EdgeInsets.only(
                      bottom: spaceBeside < _chooserWidth + 16 ? 48 : 0,
                    ),
                    child: Center(
                      child: InteractiveViewer(
                        clipBehavior: Clip.none,
                        child: Padding(
                          padding: const EdgeInsets.all(16),
                          child: Stack(
                            children: [
                              widget.fieldImage.getWidget(),
                              Positioned.fill(
                                child: CustomPaint(
                                  painter: TelemetryPainter(
                                    fieldImage: widget.fieldImage,
                                    robotSize: _robotSize,
                                    bumperOffset: _bumperOffset,
                                    currentPose: _currentPose,
                                    targetPose: _targetPose,
                                    currentPath: _currentPath,
                                    colorScheme: Theme.of(context).colorScheme,
                                    robotFeatures: _robotFeatures,
                                  ),
                                ),
                              ),
                            ],
                          ),
                        ),
                      ),
                    ),
                  ),
                  Align(
                    alignment: Alignment.bottomLeft,
                    child: _buildSimChooser(),
                  ),
                ],
              );
            },
          ),
        ).animate().fade(duration: 300.ms, curve: Curves.easeInOut),
        Expanded(
          flex: 4,
          child: Row(
            children:
                [
                      _buildGraph(
                        title: 'Robot Velocity',
                        legend: _buildLegend(
                          'Actual',
                          actual,
                          'Commanded',
                          commanded,
                        ),
                        data: _buildData(
                          maxY: 6.0,
                          horizontalInterval: 1.5,
                          spots: [
                            [
                              for (int i = 0; i < _velData.length; i++)
                                FlSpot(i * 0.033, _velData[i][1].toDouble()),
                            ],
                            [
                              for (int i = 0; i < _velData.length; i++)
                                FlSpot(i * 0.033, _velData[i][0].toDouble()),
                            ],
                          ],
                          lineColors: const [commanded, actual],
                        ),
                      ),
                      _buildGraph(
                        title: 'Angular Velocity',
                        legend: _buildLegend(
                          'Actual',
                          actual,
                          'Commanded',
                          commanded,
                        ),
                        data: _buildData(
                          minY: -2 * pi,
                          maxY: 2 * pi,
                          horizontalInterval: pi,
                          spots: [
                            [
                              for (int i = 0; i < _velData.length; i++)
                                FlSpot(i * 0.033, _velData[i][3].toDouble()),
                            ],
                            [
                              for (int i = 0; i < _velData.length; i++)
                                FlSpot(i * 0.033, _velData[i][2].toDouble()),
                            ],
                          ],
                          lineColors: const [commanded, actual],
                        ),
                      ),
                      _buildGraph(
                        title: 'Path Following Error',
                        legend: _buildLegend(
                          'XY Error',
                          xyError,
                          'Theta Error',
                          thetaError,
                        ),
                        data: _buildData(
                          maxY: 1.0,
                          horizontalInterval: 0.25,
                          spots: [
                            [
                              for (int i = 0; i < _xyErrorData.length; i++)
                                FlSpot(
                                  i * 0.033,
                                  _xyErrorData.elementAt(i).toDouble(),
                                ),
                            ],
                            [
                              for (int i = 0; i < _thetaErrorData.length; i++)
                                FlSpot(
                                  i * 0.033,
                                  _thetaErrorData.elementAt(i).toDouble(),
                                ),
                            ],
                          ],
                          lineColors: const [xyError, thetaError],
                        ),
                      ),
                    ]
                    .animate(interval: 100.ms)
                    .fade(duration: 300.ms, curve: Curves.easeInOut)
                    .slide(begin: const Offset(0, 0.3)),
          ),
        ),
      ],
    );
  }

  Widget _buildSimChooser() {
    return Padding(
      padding: const EdgeInsets.all(8.0),
      child: SizedBox(
        width: _chooserWidth,
        child: SegmentedButton<bool>(
          expandedInsets: EdgeInsets.zero,
          segments: const [
            ButtonSegment(value: true, label: Text('Simulator')),
            ButtonSegment(value: false, label: Text('Robot')),
          ],
          selected: {_useSim},
          onSelectionChanged: (val) {
            setState(() {
              _useSim = val.first;
              widget.prefs.setBool(PrefsKeys.telemetryUseSim, _useSim);
            });

            if (_useSim) {
              widget.telemetry.setServerAddress('127.0.0.1');
            } else {
              widget.telemetry.setServerAddress(
                widget.prefs.getString(PrefsKeys.ntServerAddress) ??
                    Defaults.ntServerAddress,
              );
            }
          },
        ),
      ),
    );
  }

  Widget _buildGraph({
    required String title,
    required LineChartData data,
    required Widget legend,
  }) {
    final colors = Theme.of(context).colorScheme;
    return Expanded(
      child: Card(
        elevation: 0,
        clipBehavior: Clip.antiAlias,
        margin: const EdgeInsets.fromLTRB(4, 0, 4, 8),
        color: colors.surfaceContainerLow,
        shape: RoundedRectangleBorder(
          borderRadius: BorderRadius.circular(10),
          side: BorderSide(color: colors.outlineVariant.withAlpha(165)),
        ),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.stretch,
          children: [
            Padding(
              padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 8),
              child: Wrap(
                crossAxisAlignment: WrapCrossAlignment.center,
                alignment: WrapAlignment.spaceBetween,
                spacing: 8,
                runSpacing: 4,
                children: [
                  FittedBox(
                    fit: BoxFit.scaleDown,
                    child: Text(
                      title,
                      style: const TextStyle(
                        fontSize: 14,
                        fontWeight: FontWeight.w600,
                      ),
                    ),
                  ),
                  FittedBox(fit: BoxFit.scaleDown, child: legend),
                ],
              ),
            ),
            Expanded(child: LineChart(data, duration: Duration.zero)),
          ],
        ),
      ),
    );
  }

  LineChartData _buildData({
    required List<List<FlSpot>> spots,
    required List<Color> lineColors,
    required double maxY,
    double minY = 0,
    double? horizontalInterval,
    double curveSmoothness = 0.35,
  }) {
    assert(spots.length == lineColors.length);
    final colors = Theme.of(context).colorScheme;
    final gridLine = FlLine(
      color: colors.outlineVariant.withAlpha(110),
      strokeWidth: 0.75,
    );

    return LineChartData(
      gridData: FlGridData(
        show: true,
        drawVerticalLine: true,
        drawHorizontalLine: true,
        horizontalInterval: horizontalInterval,
        getDrawingVerticalLine: (_) => gridLine,
        getDrawingHorizontalLine: (_) => gridLine,
      ),
      lineTouchData: LineTouchData(
        enabled: true,
        touchTooltipData: LineTouchTooltipData(
          getTooltipItems: (touchedSpots) {
            return touchedSpots.map((LineBarSpot touchedSpot) {
              final textStyle = TextStyle(
                color: touchedSpot.bar.color ?? colors.onSurface,
                fontWeight: FontWeight.w600,
                fontSize: 14,
              );
              return LineTooltipItem(
                touchedSpot.y.toStringAsFixed(2),
                textStyle,
              );
            }).toList();
          },
          getTooltipColor: (_) => colors.surfaceContainerHighest,
          fitInsideHorizontally: true,
          fitInsideVertically: true,
        ),
      ),
      titlesData: const FlTitlesData(
        bottomTitles: AxisTitles(sideTitles: SideTitles(showTitles: false)),
        leftTitles: AxisTitles(sideTitles: SideTitles(showTitles: false)),
        topTitles: AxisTitles(sideTitles: SideTitles(showTitles: false)),
        rightTitles: AxisTitles(sideTitles: SideTitles(showTitles: false)),
      ),
      borderData: FlBorderData(show: false),
      minX: 0,
      maxX: 5,
      minY: minY,
      maxY: maxY,
      lineBarsData: [
        for (int i = 0; i < spots.length; i++)
          LineChartBarData(
            spots: spots[i],
            isCurved: true,
            curveSmoothness: curveSmoothness,
            color: lineColors[i],
            barWidth: 2,
            isStrokeCapRound: true,
            dotData: const FlDotData(show: false),
            belowBarData: BarAreaData(
              show: true,
              gradient: LinearGradient(
                colors: [
                  lineColors[i].withAlpha(38),
                  lineColors[i].withAlpha(0),
                ],
                begin: Alignment.topCenter,
                end: Alignment.bottomCenter,
              ),
            ),
          ),
      ],
    );
  }

  Widget _buildLegend(
    String firstLabel,
    Color first,
    String secondLabel,
    Color second,
  ) {
    return Row(
      mainAxisSize: MainAxisSize.min,
      spacing: 12,
      children: [
        _buildLegendItem(firstLabel, first),
        _buildLegendItem(secondLabel, second),
      ],
    );
  }

  Widget _buildLegendItem(String label, Color color) {
    return Row(
      mainAxisSize: MainAxisSize.min,
      children: [
        Container(
          width: 12,
          height: 3,
          decoration: BoxDecoration(
            color: color,
            borderRadius: BorderRadius.circular(2),
          ),
        ),
        const SizedBox(width: 5),
        Text(
          label,
          style: TextStyle(
            color: Theme.of(context).colorScheme.onSurfaceVariant,
            fontSize: 12,
          ),
        ),
      ],
    );
  }
}

class TelemetryPainter extends CustomPainter {
  final FieldImage fieldImage;
  final Size robotSize;
  final Translation2d bumperOffset;
  final Pose2d? currentPose;
  final Pose2d? targetPose;
  final List<Pose2d>? currentPath;
  final ColorScheme colorScheme;
  final List<Feature> robotFeatures;

  static double scale = 1;

  const TelemetryPainter({
    required this.fieldImage,
    required this.robotSize,
    required this.bumperOffset,
    this.currentPose,
    this.targetPose,
    this.currentPath,
    required this.colorScheme,
    required this.robotFeatures,
  });

  @override
  void paint(Canvas canvas, Size size) {
    scale = size.width / fieldImage.defaultSize.width;

    if (currentPath != null) {
      Paint p = Paint()
        ..color = colorScheme.secondary
        ..style = PaintingStyle.stroke
        ..strokeWidth = 2;

      Path path = Path();
      for (int i = 0; i < currentPath!.length; i++) {
        Offset offset = PathPainterUtil.pointToPixelOffset(
          currentPath![i].translation,
          scale,
          fieldImage,
        );
        if (i == 0) {
          path.moveTo(offset.dx, offset.dy);
        } else {
          path.lineTo(offset.dx, offset.dy);
        }
      }

      canvas.drawPath(path, p);
    }

    if (targetPose != null) {
      PathPainterUtil.paintRobotOutline(
        targetPose!,
        fieldImage,
        robotSize,
        bumperOffset,
        scale,
        canvas,
        Colors.grey[600]!.withAlpha(200),
        colorScheme.surfaceContainer,
        robotFeatures,
      );
    }

    if (currentPose != null) {
      PathPainterUtil.paintRobotOutline(
        currentPose!,
        fieldImage,
        robotSize,
        bumperOffset,
        scale,
        canvas,
        colorScheme.primary,
        colorScheme.surfaceContainer,
        robotFeatures,
      );
    }
  }

  @override
  bool shouldRepaint(TelemetryPainter oldDelegate) {
    return oldDelegate.fieldImage != fieldImage ||
        oldDelegate.robotSize != robotSize ||
        oldDelegate.currentPose != currentPose ||
        oldDelegate.targetPose != targetPose ||
        !listEquals(oldDelegate.currentPath, oldDelegate.currentPath);
  }
}
