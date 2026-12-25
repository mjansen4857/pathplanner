import 'dart:convert';

import 'package:file/file.dart';
import 'package:material_ui/material_ui.dart';
import 'package:function_tree/function_tree.dart';
import 'package:path/path.dart';
import 'package:pathplanner/pathfinding/nav_grid.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:pathplanner/util/path_painter_util.dart';
import 'package:pathplanner/widgets/number_text_field.dart';

class NavGridPage extends StatefulWidget {
  final Directory deployDirectory;
  final FieldImage fieldImage;
  final FileSystem fs;

  const NavGridPage({
    super.key,
    required this.deployDirectory,
    required this.fs,
    required this.fieldImage,
  });

  @override
  State<NavGridPage> createState() => _NavGridPageState();
}

class _NavGridPageState extends State<NavGridPage> {
  bool _loading = true;
  bool _adding = true;
  late NavGrid _grid;

  @override
  void initState() {
    super.initState();

    File gridFile = widget.fs.file(
      join(widget.deployDirectory.path, 'navgrid.json'),
    );
    // Keep project file access off the UI thread.
    // ignore: avoid_slow_async_io
    gridFile.exists().then((value) async {
      if (value) {
        String fileContent = gridFile.readAsStringSync();
        Map<String, dynamic> json = jsonDecode(fileContent);
        setState(() {
          _grid = NavGrid.fromJson(json);
          _loading = false;
        });
      }
    });
  }

  @override
  Widget build(BuildContext context) {
    if (_loading) {
      return const Center(child: CircularProgressIndicator());
    }

    return Stack(
      children: [
        Center(
          child: InteractiveViewer(
            child: GestureDetector(
              onTapUp: (details) {
                double x = _xPixelsToMeters(details.localPosition.dx);
                double y = _yPixelsToMeters(details.localPosition.dy);

                int row = (y / _grid.nodeSizeMeters).floor();
                int col = (x / _grid.nodeSizeMeters).floor();

                if (row >= 0 &&
                    row < _grid.grid.length &&
                    col >= 0 &&
                    col < _grid.grid[row].length) {
                  setState(() {
                    _grid.grid[row][col] = !_grid.grid[row][col];
                  });

                  _saveNavGrid();
                }
              },
              onPanStart: (details) {
                double x = _xPixelsToMeters(details.localPosition.dx);
                double y = _yPixelsToMeters(details.localPosition.dy);

                int row = (y / _grid.nodeSizeMeters).floor();
                int col = (x / _grid.nodeSizeMeters).floor();

                if (row >= 0 &&
                    row < _grid.grid.length &&
                    col >= 0 &&
                    col < _grid.grid[row].length) {
                  _adding = !_grid.grid[row][col];
                }
              },
              onPanUpdate: (details) {
                double x = _xPixelsToMeters(details.localPosition.dx);
                double y = _yPixelsToMeters(details.localPosition.dy);

                int row = (y / _grid.nodeSizeMeters).floor();
                int col = (x / _grid.nodeSizeMeters).floor();

                if (row >= 0 &&
                    row < _grid.grid.length &&
                    col >= 0 &&
                    col < _grid.grid[row].length) {
                  setState(() {
                    _grid.grid[row][col] = _adding;
                  });
                }
              },
              onPanEnd: (_) {
                _saveNavGrid();
              },
              child: Padding(
                padding: const EdgeInsets.all(48),
                child: Stack(
                  children: [
                    widget.fieldImage.getWidget(),
                    Positioned.fill(
                      child: CustomPaint(
                        painter: _NavigationPainter(
                          fieldImage: widget.fieldImage,
                          grid: _grid.grid,
                          nodeSizeMeters: _grid.nodeSizeMeters,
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
          alignment: Alignment.bottomRight,
          child: Padding(
            padding: const EdgeInsets.all(12),
            child: SizedBox(
              height: 40,
              child: FloatingActionButton.extended(
                label: const Text('Edit Grid'),
                icon: const Icon(Icons.edit_outlined, size: 20),
                elevation: 2,
                backgroundColor: Theme.of(context).colorScheme.primary,
                foregroundColor: Theme.of(context).colorScheme.onPrimary,
                shape: RoundedRectangleBorder(
                  borderRadius: BorderRadius.circular(10),
                ),
                onPressed: _showEditDialog,
              ),
            ),
          ),
        ),
      ],
    );
  }

  void _showEditDialog() {
    TextEditingController nodeSizeController = TextEditingController();
    TextEditingController fieldLengthController = TextEditingController();
    TextEditingController fieldWidthController = TextEditingController();

    showDialog(
      context: this.context,
      builder: (context) {
        ColorScheme colorScheme = Theme.of(context).colorScheme;
        return AlertDialog(
          scrollable: true,
          title: const Text('Edit Grid'),
          contentPadding: const EdgeInsets.symmetric(
            horizontal: 24,
            vertical: 16,
          ),
          content: SizedBox(
            width: 410,
            child: Column(
              mainAxisSize: MainAxisSize.min,
              crossAxisAlignment: CrossAxisAlignment.start,
              children: [
                NumberTextField(
                  initialValue: _grid.nodeSizeMeters,
                  label: 'Node Size (M)',
                  arrowKeyIncrement: 0.05,
                  minValue: 0.01,
                  controller: nodeSizeController,
                ),
                const SizedBox(height: 6),
                const Text(
                  'Larger node size = more performance, but less accuracy',
                  style: TextStyle(fontSize: 12),
                ),
                const SizedBox(height: 16),
                Row(
                  children: [
                    Expanded(
                      child: NumberTextField(
                        initialValue: _grid.fieldSize.width,
                        label: 'Field Length (M)',
                        minValue: 0.01,
                        controller: fieldLengthController,
                      ),
                    ),
                    const SizedBox(width: 8),
                    Expanded(
                      child: NumberTextField(
                        initialValue: _grid.fieldSize.height,
                        label: 'Field Width (M)',
                        minValue: 0.01,
                        controller: fieldWidthController,
                      ),
                    ),
                  ],
                ),
                const SizedBox(height: 16),
                Row(
                  crossAxisAlignment: CrossAxisAlignment.start,
                  children: [
                    Icon(
                      Icons.warning_amber_rounded,
                      size: 20,
                      color: colorScheme.error,
                    ),
                    const SizedBox(width: 8),
                    const Expanded(
                      child: Text(
                        'Note: Changing these attributes will clear the navgrid. This cannot be undone.',
                        style: TextStyle(fontSize: 13),
                      ),
                    ),
                  ],
                ),
              ],
            ),
          ),
          actions: [
            TextButton(
              onPressed: () async {
                String fileContent = await DefaultAssetBundle.of(this.context)
                    .loadString('resources/default_navgrid.json');

                setState(() {
                  _grid = NavGrid.fromJson(jsonDecode(fileContent));
                });
                _saveNavGrid();

                if (mounted) {
                  Navigator.of(this.context).pop();
                }
              },
              child: const Text('Restore Default'),
            ),
            FilledButton(
              onPressed: () {
                if (nodeSizeController.text.isNotEmpty &&
                    fieldLengthController.text.isNotEmpty &&
                    fieldWidthController.text.isNotEmpty) {
                  num nodeSize = nodeSizeController.text.interpret();
                  num fieldLength = fieldLengthController.text.interpret();
                  num fieldWidth = fieldWidthController.text.interpret();

                  setState(() {
                    _grid = NavGrid.blankGrid(
                      nodeSizeMeters: nodeSize,
                      fieldSize: Size(
                        fieldLength.toDouble(),
                        fieldWidth.toDouble(),
                      ),
                    );
                  });
                  _saveNavGrid();
                  Navigator.of(context).pop();
                }
              },
              child: const Text('Confirm'),
            ),
          ],
        );
      },
    );
  }

  double _xPixelsToMeters(double pixels) {
    return PathPainterUtil.xPixelsToMeters(
          pixels - 48,
          _NavigationPainter.scale,
          widget.fieldImage,
        ) +
        _gridWidthMeters / 2;
  }

  double _yPixelsToMeters(double pixels) {
    return PathPainterUtil.yPixelsToMeters(
          pixels - 48,
          _NavigationPainter.scale,
          widget.fieldImage,
        ) +
        _gridHeightMeters / 2;
  }

  double get _gridWidthMeters =>
      (_grid.grid.isEmpty ? 0 : _grid.grid.first.length) *
      _grid.nodeSizeMeters.toDouble();

  double get _gridHeightMeters =>
      _grid.grid.length * _grid.nodeSizeMeters.toDouble();

  void _saveNavGrid() {
    widget.fs
        .file(join(widget.deployDirectory.path, 'navgrid.json'))
        .writeAsString(jsonEncode(_grid));
  }
}

class _NavigationPainter extends CustomPainter {
  final FieldImage fieldImage;

  final num nodeSizeMeters;
  final List<List<bool>> grid;

  static double scale = 1;

  _NavigationPainter({
    required this.fieldImage,
    required this.grid,
    required this.nodeSizeMeters,
  });

  @override
  void paint(Canvas canvas, Size size) {
    scale = size.width / fieldImage.defaultSize.width;
    final gridWidthMeters =
        (grid.isEmpty ? 0 : grid.first.length) * nodeSizeMeters;
    final gridHeightMeters = grid.length * nodeSizeMeters;

    var outlinePaint = Paint()
      ..style = PaintingStyle.stroke
      ..color = Colors.white.withAlpha(68)
      ..strokeWidth = 0.75;
    var fillPaint = Paint()
      ..style = PaintingStyle.fill
      ..color = Colors.red.withAlpha(100);

    for (int row = 0; row < grid.length; row++) {
      for (int col = 0; col < grid[row].length; col++) {
        Offset tl = PathPainterUtil.pointToPixelOffset(
          Translation2d(
            col * nodeSizeMeters - gridWidthMeters / 2,
            row * nodeSizeMeters - gridHeightMeters / 2,
          ),
          scale,
          fieldImage,
        );
        Offset br = PathPainterUtil.pointToPixelOffset(
          Translation2d(
            (col + 1) * nodeSizeMeters - gridWidthMeters / 2,
            (row + 1) * nodeSizeMeters - gridHeightMeters / 2,
          ),
          scale,
          fieldImage,
        );

        if (grid[row][col]) {
          canvas.drawRect(Rect.fromPoints(tl, br), fillPaint);
        }
        canvas.drawRect(Rect.fromPoints(tl, br), outlinePaint);
      }
    }
  }

  @override
  bool shouldRepaint(covariant CustomPainter oldDelegate) {
    return true;
  }
}
