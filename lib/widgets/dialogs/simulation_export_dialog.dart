import 'dart:io';

import 'package:file_selector/file_selector.dart';
import 'package:material_ui/material_ui.dart';
import 'package:path/path.dart' as path;
import 'package:pathplanner/export/simulation_export.dart';
import 'package:pathplanner/export/simulation_renderer.dart';
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/services/log.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';

Future<void> showSimulationExportDialog(
  BuildContext context, {
  required String name,
  required FieldImage fieldImage,
  required List<PathSimulationResult> routes,
  required SharedPreferences prefs,
}) => showDialog<void>(
  context: context,
  builder: (context) => SimulationExportDialog(
    name: name,
    fieldImage: fieldImage,
    routes: routes,
    prefs: prefs,
  ),
);

class SimulationExportDialog extends StatefulWidget {
  final String name;
  final FieldImage fieldImage;
  final List<PathSimulationResult> routes;
  final SharedPreferences prefs;

  const SimulationExportDialog({
    super.key,
    required this.name,
    required this.fieldImage,
    required this.routes,
    required this.prefs,
  });

  @override
  State<SimulationExportDialog> createState() => _SimulationExportDialogState();
}

class _SimulationExportDialogState extends State<SimulationExportDialog>
    with SingleTickerProviderStateMixin {
  late final _renderer = SimulationRenderer(
    fieldImage: widget.fieldImage,
    routes: widget.routes,
    prefs: widget.prefs,
    colorScheme: Theme.of(context).colorScheme,
  );
  late final _prepared = _renderer.prepare();
  late final AnimationController _playback;
  var _format = SimulationExportFormat.png;
  bool _saving = false;
  bool _cancelRequested = false;
  double? _progress;
  String? _error;

  bool get _animated => _format == SimulationExportFormat.webp;
  bool get _encoding => !_cancelRequested && (_progress ?? 1) < 1;

  @override
  void initState() {
    super.initState();
    _playback = AnimationController(vsync: this);
  }

  @override
  void dispose() {
    _playback.dispose();
    _renderer.dispose();
    super.dispose();
  }

  void _select(Set<SimulationExportFormat> selection) {
    setState(() {
      _format = selection.single;
      _error = null;
    });
    _playback.reset();
    if (_animated) {
      _playback.duration = Duration(
        microseconds:
            (_renderer.durationSeconds * Duration.microsecondsPerSecond)
                .round(),
      );
      _playback.repeat();
    }
  }

  Future<void> _save() async {
    if (_saving) return;
    setState(() {
      _saving = true;
      _cancelRequested = false;
      _error = null;
    });
    _playback.stop();
    try {
      final extension = _format.name;
      final location = await getSaveLocation(
        suggestedName: '${widget.name}.$extension',
        acceptedTypeGroups: [
          XTypeGroup(label: extension.toUpperCase(), extensions: [extension]),
        ],
      );
      if (location == null || !mounted) return;
      var destination = location.path;
      if (path.extension(destination).isEmpty) {
        destination += '.$extension';
        // The native dialog only confirmed overwrites for the chosen path.
        if (File(destination).existsSync()) {
          throw FormatException(
            'Select the existing .$extension file to replace it.',
          );
        }
      }
      await saveSimulation(
        renderer: _renderer,
        format: _format,
        destination: destination,
        onProgress: (value) {
          if (!mounted || _cancelRequested) throw const _ExportCancelled();
          setState(() => _progress = value);
        },
      );
      if (mounted) Navigator.of(context).pop();
    } on _ExportCancelled {
      // The encoder stopped before the destination was opened.
      return;
    } catch (error, stack) {
      Log.error('Failed to export simulation', error, stack);
      _error = switch (error) {
        FormatException() => error.message,
        FileSystemException() =>
          'Could not write the file. Choose another location.',
        _ => 'Could not export the image. Please try again.',
      };
    } finally {
      if (mounted && ModalRoute.of(context)?.isCurrent == true) {
        setState(() {
          _saving = false;
          _progress = null;
        });
        if (_animated) _playback.repeat();
      }
    }
  }

  void _cancel() {
    if (_saving) {
      if (_encoding) {
        setState(() => _cancelRequested = true);
      }
    } else {
      Navigator.of(context).pop();
    }
  }

  @override
  Widget build(BuildContext context) {
    final theme = Theme.of(context);
    final size = _animated ? _renderer.animationSize : _renderer.stillSize;
    final dimensions = '${size.width.toInt()} × ${size.height.toInt()}';
    return PopScope(
      canPop: !_saving,
      child: Dialog(
        insetPadding: const EdgeInsets.all(16),
        constraints: const BoxConstraints(maxWidth: 800),
        child: Padding(
          padding: const EdgeInsets.all(20),
          child: FutureBuilder<void>(
            future: _prepared,
            builder: (context, snapshot) {
              final ready =
                  snapshot.connectionState == ConnectionState.done &&
                  !snapshot.hasError;
              return Column(
                mainAxisSize: MainAxisSize.min,
                children: [
                  Row(
                    children: [
                      Expanded(
                        child: Column(
                          crossAxisAlignment: CrossAxisAlignment.start,
                          children: [
                            Text(
                              'Export Image',
                              style: theme.dialogTheme.titleTextStyle,
                            ),
                            const SizedBox(height: 4),
                            Text(
                              widget.name,
                              maxLines: 1,
                              overflow: TextOverflow.ellipsis,
                              style: theme.textTheme.bodyMedium?.copyWith(
                                color: theme.colorScheme.onSurfaceVariant,
                              ),
                            ),
                          ],
                        ),
                      ),
                      const SizedBox(width: 12),
                      SegmentedButton<SimulationExportFormat>(
                        showSelectedIcon: false,
                        segments: [
                          const ButtonSegment(
                            value: SimulationExportFormat.png,
                            icon: Icon(Icons.image_outlined),
                            label: Text('Still image'),
                          ),
                          ButtonSegment(
                            value: SimulationExportFormat.webp,
                            enabled: _renderer.durationSeconds > 0,
                            icon: const Icon(Icons.movie_outlined),
                            label: const Text('Animation'),
                          ),
                        ],
                        selected: {_format},
                        onSelectionChanged: ready && !_saving ? _select : null,
                      ),
                    ],
                  ),
                  const SizedBox(height: 16),
                  Flexible(
                    child: Container(
                      padding: const EdgeInsets.all(8),
                      decoration: BoxDecoration(
                        color: theme.colorScheme.surface,
                        borderRadius: BorderRadius.circular(10),
                        border: Border.all(
                          color: theme.colorScheme.outlineVariant,
                        ),
                      ),
                      child: AspectRatio(
                        aspectRatio: size.aspectRatio,
                        child: snapshot.hasError
                            ? const Center(
                                child: Text(
                                  'Could not load the field preview.',
                                ),
                              )
                            : !ready
                            ? const Center(child: CircularProgressIndicator())
                            : RepaintBoundary(
                                child: CustomPaint(
                                  painter: _PreviewPainter(
                                    _renderer,
                                    _animated ? _playback : null,
                                  ),
                                ),
                              ),
                      ),
                    ),
                  ),
                  const SizedBox(height: 16),
                  Row(
                    children: [
                      Expanded(
                        child: _progress != null
                            ? LinearProgressIndicator(
                                value: _progress,
                                borderRadius: BorderRadius.circular(4),
                              )
                            : Text(
                                _error ??
                                    (_animated
                                        ? 'WebP  ·  $dimensions  ·  30 fps  ·  ${_renderer.durationSeconds.toStringAsFixed(2)} s'
                                        : 'PNG  ·  $dimensions'),
                                style: theme.textTheme.bodyMedium?.copyWith(
                                  fontFeatures: const [
                                    FontFeature.tabularFigures(),
                                  ],
                                  color: _error == null
                                      ? theme.colorScheme.onSurfaceVariant
                                      : theme.colorScheme.error,
                                ),
                              ),
                      ),
                      const SizedBox(width: 16),
                      TextButton(
                        onPressed: !_saving || _encoding ? _cancel : null,
                        child: const Text('Cancel'),
                      ),
                      const SizedBox(width: 8),
                      FilledButton.icon(
                        onPressed: ready && !_saving ? _save : null,
                        icon: const Icon(Icons.save_alt_rounded, size: 18),
                        label: Text(_saving ? 'Saving…' : 'Save'),
                      ),
                    ],
                  ),
                ],
              );
            },
          ),
        ),
      ),
    );
  }
}

class _ExportCancelled implements Exception {
  const _ExportCancelled();
}

class _PreviewPainter extends CustomPainter {
  final SimulationRenderer renderer;
  final Animation<double>? playback;

  _PreviewPainter(this.renderer, this.playback) : super(repaint: playback);

  @override
  void paint(Canvas canvas, Size size) {
    final time = playback == null
        ? null
        : playback!.value * renderer.durationSeconds;
    renderer.paint(canvas, size, timeSeconds: time);
  }

  @override
  bool shouldRepaint(_PreviewPainter oldDelegate) =>
      renderer != oldDelegate.renderer || playback != oldDelegate.playback;
}
