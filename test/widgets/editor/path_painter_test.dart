import 'dart:typed_data';
import 'dart:ui' as ui;

import 'package:file/memory.dart';
import 'package:material_ui/material_ui.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/path/path.dart' as path_model;
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/path/waypoint.dart';
import 'package:pathplanner/util/path_painter_util.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/editor/path_painter.dart';
import 'package:pathplanner/widgets/editor/preview_route_color.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';

void main() {
  TestWidgetsFlutterBinding.ensureInitialized();

  late SharedPreferences prefs;
  late FieldImage fieldImage;

  setUp(() async {
    SharedPreferences.setMockInitialValues({
      PrefsKeys.showGrid: false,
      PrefsKeys.robotWidth: 0.8,
      PrefsKeys.robotLength: 0.8,
      PrefsKeys.bumperOffsetX: 0.0,
      PrefsKeys.bumperOffsetY: 0.0,
      PrefsKeys.flModuleX: 0.25,
      PrefsKeys.flModuleY: 0.25,
      PrefsKeys.frModuleX: 0.25,
      PrefsKeys.frModuleY: -0.25,
      PrefsKeys.blModuleX: -0.25,
      PrefsKeys.blModuleY: 0.25,
      PrefsKeys.brModuleX: -0.25,
      PrefsKeys.brModuleY: -0.25,
    });
    prefs = await SharedPreferences.getInstance();
    fieldImage = FieldImage.official(OfficialField.chargedUp);
  });

  path_model.Path makePath({
    List<path_model.PathNode>? nodes,
    List<path_model.PathBranch>? branches,
  }) {
    return path_model.Path(
      name: 'render',
      nodes:
          nodes ??
          [
            path_model.PathNode(
              id: 'a',
              waypoint: TranslationWaypoint(
                position: const Translation2d(1, 4),
              ),
              editorPosition: const Offset(0, 0),
            ),
            path_model.PathNode(
              id: 'b',
              waypoint: TranslationWaypoint(
                position: const Translation2d(4, 4),
              ),
              editorPosition: const Offset(0, 200),
            ),
          ],
      branches:
          branches ??
          [path_model.PathBranch(id: 'ab', sourceId: 'a', targetId: 'b')],
      fs: MemoryFileSystem(),
      pathDir: '/paths',
    );
  }

  PathPainter painter(
    path_model.Path path, {
    Set<String>? visibleNodeIds,
    bool simple = false,
    String? selectedNodeId,
    List<PathSimulationResult> simulations = const [],
  }) {
    return PathPainter(
      colorScheme: const ColorScheme.light(),
      paintPaths: [PaintPath(path: path, visibleNodeIds: visibleNodeIds)],
      fieldImage: fieldImage,
      prefs: prefs,
      simple: simple,
      selectedNodeId: selectedNodeId,
      showWaypointRobotPreviews: false,
      simulations: simulations,
      simulationDurationSeconds: 1,
    );
  }

  test('event diamonds are anchored at the recorded robot pose', () async {
    final path = makePath();
    const pose = Pose2d(Translation2d(2, 3), Rotation2d());
    final samples = [
      PathSimulationSample(
        timeSeconds: 0,
        state: PathSimulationState.atRest(pose),
      ),
    ];
    final before = await _render(
      painter(path, simple: true, simulations: [PathSimulationResult(samples)]),
    );
    final after = await _render(
      painter(
        path,
        simple: true,
        simulations: [
          PathSimulationResult(
            samples,
            branchEventMarkers: [
              const PathBranchEventMarker(
                branchId: 'ab',
                eventIndex: 0,
                name: 'Intake',
                timeSeconds: 0,
                pose: pose,
              ),
              const PathBranchEventMarker(
                branchId: 'ab',
                eventIndex: 1,
                name: 'Score',
                timeSeconds: 0,
                pose: pose,
              ),
            ],
          ),
        ],
      ),
    );
    final point = PathPainterUtil.pointToPixelOffset(
      pose.translation,
      PathPainter.scale,
      fieldImage,
    );
    expect(_hasDifferenceNear(before, after, point, radius: 9), isTrue);
    expect(
      _containsColorNear(
        after,
        point,
        _rgba(const ColorScheme.light().tertiary),
        5,
      ),
      isTrue,
    );
  });

  test('renders only branches and nodes in the visible ancestor set', () async {
    final a = path_model.PathNode(
      id: 'a',
      waypoint: TranslationWaypoint(position: const Translation2d(1, 4)),
      editorPosition: Offset.zero,
    );
    final b = path_model.PathNode(
      id: 'b',
      waypoint: TranslationWaypoint(position: const Translation2d(4, 4)),
      editorPosition: const Offset(0, 200),
    );
    final c = path_model.PathNode(
      id: 'c',
      waypoint: TranslationWaypoint(position: const Translation2d(7, 4)),
      editorPosition: const Offset(0, 400),
    );
    final path = makePath(
      nodes: [a, b, c],
      branches: [
        path_model.PathBranch(id: 'ab', sourceId: 'a', targetId: 'b'),
        path_model.PathBranch(id: 'bc', sourceId: 'b', targetId: 'c'),
      ],
    );
    final ancestorsOnly = await _render(
      painter(path, visibleNodeIds: {'a', 'b'}),
    );
    final allNodes = await _render(painter(path));
    final hiddenNode = PathPainterUtil.pointToPixelOffset(
      c.waypoint.position,
      PathPainter.scale,
      fieldImage,
    );
    final hiddenBranchMidpoint = PathPainterUtil.pointToPixelOffset(
      const Translation2d(5.5, 4),
      PathPainter.scale,
      fieldImage,
    );

    expect(
      _hasDifferenceNear(ancestorsOnly, allNodes, hiddenNode, radius: 18),
      isTrue,
    );
    expect(
      _hasDifferenceNear(
        ancestorsOnly,
        allNodes,
        hiddenBranchMidpoint,
        radius: 8,
      ),
      isTrue,
    );
  });

  test('parallel branches render as separately offset dotted traces', () async {
    final single = makePath();
    final parallel = makePath(
      branches: [
        path_model.PathBranch(id: 'one', sourceId: 'a', targetId: 'b'),
        path_model.PathBranch(id: 'two', sourceId: 'a', targetId: 'b'),
      ],
    );
    final oneTrace = await _render(painter(single));
    final twoTraces = await _render(painter(parallel));
    final midpoint = PathPainterUtil.pointToPixelOffset(
      const Translation2d(2.5, 4),
      PathPainter.scale,
      fieldImage,
    );

    expect(
      _hasDifferenceNear(oneTrace, twoTraces, midpoint, radius: 12),
      isTrue,
    );
  });

  test('one-node graph uses combined start and end styling', () async {
    final path = makePath(
      nodes: [
        path_model.PathNode(
          id: 'only',
          waypoint: TranslationWaypoint(position: const Translation2d(2, 4)),
          editorPosition: Offset.zero,
        ),
      ],
      branches: [],
    );
    final image = await _render(painter(path));
    final center = PathPainterUtil.pointToPixelOffset(
      const Translation2d(2, 4),
      PathPainter.scale,
      fieldImage,
    );

    expect(
      _containsColorNear(image, center, const [244, 67, 54, 255], 12),
      isTrue,
    );
    expect(
      _containsColorNear(image, center, const [76, 175, 80, 255], 18),
      isTrue,
    );
  });

  test('non-simple pose nodes show the field heading handle', () async {
    final pose = path_model.PathNode(
      id: 'pose',
      waypoint: PoseWaypoint(
        position: const Translation2d(2, 4),
        rotation: const Rotation2d(),
      ),
      editorPosition: Offset.zero,
    );
    final path = makePath(nodes: [pose], branches: []);
    final simple = await _render(painter(path, simple: true));
    final editable = await _render(painter(path));
    final handle = PathPainterUtil.pointToPixelOffset(
      const Translation2d(2.4, 4),
      PathPainter.scale,
      fieldImage,
    );

    expect(_hasDifferenceNear(simple, editable, handle, radius: 12), isTrue);

    final center = PathPainterUtil.pointToPixelOffset(
      pose.waypoint.position,
      PathPainter.scale,
      fieldImage,
    );
    final midpoint = Offset.lerp(center, handle, 0.5)!;
    expect(
      _hasDifferenceNear(simple, editable, midpoint, radius: 1),
      isFalse,
      reason: 'the heading control should be a drag dot without a line',
    );
  });

  test(
    'point-towards target renders only for the selected editable node',
    () async {
      final point = path_model.PathNode(
        id: 'point',
        waypoint: PointTowardsWaypoint(
          position: const Translation2d(2, 4),
          targetPosition: const Translation2d(4, 2),
        ),
        editorPosition: Offset.zero,
      );
      final path = makePath(nodes: [point], branches: []);
      final unselected = await _render(painter(path));
      final selected = await _render(painter(path, selectedNodeId: point.id));
      final simple = await _render(
        painter(path, simple: true, selectedNodeId: point.id),
      );
      final target = PathPainterUtil.pointToPixelOffset(
        const Translation2d(4, 2),
        PathPainter.scale,
        fieldImage,
      );

      expect(
        _hasDifferenceNear(unselected, selected, target, radius: 28),
        isTrue,
      );
      expect(
        _hasDifferenceNear(unselected, simple, target, radius: 28),
        isFalse,
      );
      expect(
        _containsColorNear(selected, target, _rgba(Colors.orange), 20),
        isTrue,
      );
    },
  );

  test('route hues rotate with the primary preview color', () {
    for (final primary in [const Color(0xFF0080FF), const Color(0xFF00AA00)]) {
      final scheme = const ColorScheme.light().copyWith(primary: primary);
      final primaryHue = HSLColor.fromColor(primary).hue;
      expect(previewRouteColor(scheme, 0), primary);
      for (final index in [1, 2, 3]) {
        final hue = HSLColor.fromColor(previewRouteColor(scheme, index)).hue;
        expect(hue, closeTo((primaryHue + index * 137.508) % 360, 1));
      }
    }
  });

  test(
    'draws a Choreo line before playback and skips jumps during playback',
    () async {
      PathSimulationState pose(num x) => PathSimulationState.atRest(
        Pose2d(Translation2d(x, 1), const Rotation2d()),
      );
      final recording = PathSimulationResult([
        PathSimulationSample(timeSeconds: 0, state: pose(2)),
        PathSimulationSample(timeSeconds: 1, state: pose(4)),
      ]);
      final preview = PathSimulationResult([
        PathSimulationSample(timeSeconds: 0, state: pose(-4)),
        PathSimulationSample(
          timeSeconds: 1,
          state: pose(2),
          stateBeforeJump: pose(-2),
        ),
        PathSimulationSample(timeSeconds: 2, state: pose(4)),
      ]);
      Future<_RenderedImage> render({
        bool active = false,
        bool hovered = false,
      }) => _render(
        PathPainter(
          colorScheme: const ColorScheme.light(),
          paintPaths: const [],
          choreoTrajectories: {'command': recording},
          fieldImage: fieldImage,
          prefs: prefs,
          hoveredOccurrenceId: hovered ? 'command' : null,
          simulations: active ? [preview] : const [],
        ),
      );
      final idle = await render();
      final highlighted = await render(active: true, hovered: true);
      final playing = await render(active: true);
      Offset point(num x) => PathPainterUtil.pointToPixelOffset(
        Translation2d(x, 1),
        PathPainter.scale,
        fieldImage,
      );
      expect(
        _containsColorNear(idle, point(3), _rgba(Colors.grey.shade600), 3),
        isTrue,
      );
      expect(
        _containsColorNear(highlighted, point(3), _rgba(Colors.orange), 3),
        isTrue,
      );
      expect(_hasDifferenceNear(idle, playing, point(-3), radius: 3), isTrue);
      expect(_hasDifferenceNear(idle, playing, point(0), radius: 3), isFalse);
    },
  );

  test(
    'hovered PathPlanner branches cover overlapping simulation lines',
    () async {
      final path = makePath();
      final image = await _render(
        PathPainter(
          colorScheme: const ColorScheme.light(),
          paintPaths: [PaintPath(path: path)],
          simple: true,
          hoveredOccurrenceId: path.name,
          fieldImage: fieldImage,
          prefs: prefs,
          simulations: [
            PathSimulationResult([
              for (final (index, node) in path.nodes.indexed)
                PathSimulationSample(
                  timeSeconds: index.toDouble(),
                  state: PathSimulationState.atRest(
                    Pose2d(node.waypoint.position, const Rotation2d()),
                  ),
                ),
            ]),
          ],
        ),
      );
      final midpoint = PathPainterUtil.pointToPixelOffset(
        const Translation2d(2.5, 4),
        PathPainter.scale,
        fieldImage,
      );
      expect(
        _containsColorNear(image, midpoint, _rgba(Colors.orange), 6),
        isTrue,
      );
    },
  );

  test(
    'shared Choreo intervals are drawn once between simulated paths',
    () async {
      PathSimulationSample sample(double x, {bool choreo = false}) =>
          PathSimulationSample(
            timeSeconds: x + 4,
            state: PathSimulationState.atRest(
              Pose2d(Translation2d(x, 1), const Rotation2d()),
            ),
            isChoreo: choreo,
          );
      final recording = PathSimulationResult([
        sample(-2, choreo: true),
        sample(0, choreo: true),
        sample(2, choreo: true),
      ]);
      final route = PathSimulationResult([
        sample(-4),
        ...recording.samples.take(2),
        sample(2),
        sample(4),
      ]);
      Future<_RenderedImage> render(List<PathSimulationResult> routes) =>
          _render(
            PathPainter(
              colorScheme: const ColorScheme.light(),
              paintPaths: const [],
              choreoTrajectories: {'command': recording},
              fieldImage: fieldImage,
              prefs: prefs,
              simulations: routes,
            ),
          );
      final idle = await render([]);
      final active = await render([route, route]);
      for (final x in [-3, -1, 1, 3]) {
        final point = PathPainterUtil.pointToPixelOffset(
          Translation2d(x, 1),
          PathPainter.scale,
          fieldImage,
        );
        expect(
          _hasDifferenceNear(idle, active, point, radius: 3),
          x.abs() == 3,
        );
      }
    },
  );

  test('each preview trace and robot uses its traversal color', () async {
    PathSimulationResult traversalAt(double y) => PathSimulationResult([
      PathSimulationSample(
        timeSeconds: 0,
        state: PathSimulationState.atRest(
          Pose2d(Translation2d(1, y), const Rotation2d()),
        ),
      ),
      PathSimulationSample(
        timeSeconds: 1,
        state: PathSimulationState.atRest(
          Pose2d(Translation2d(3, y), const Rotation2d()),
        ),
      ),
    ]);

    final image = await _render(
      painter(makePath(), simulations: [traversalAt(-2), traversalAt(2)]),
    );
    const scheme = ColorScheme.light();
    expect(previewRouteColor(scheme, 0), scheme.primary);
    expect(previewRouteColor(scheme, 1), isNot(scheme.primary));

    for (final (index, y) in [-2.0, 2.0].indexed) {
      final color = previewRouteColor(scheme, index);
      final traceColor = color.withAlpha(150);
      final traceMidpoint = PathPainterUtil.pointToPixelOffset(
        Translation2d(2, y),
        PathPainter.scale,
        fieldImage,
      );
      expect(
        _containsColorNear(image, traceMidpoint, _rgba(traceColor), 4) ||
            _containsColorNear(
              image,
              traceMidpoint,
              _premultipliedRgba(traceColor),
              4,
            ),
        isTrue,
      );
      final frontLeftModule = PathPainterUtil.pointToPixelOffset(
        Translation2d(1.25, y + 0.25),
        PathPainter.scale,
        fieldImage,
      );
      expect(
        _containsColorNear(image, frontLeftModule, _rgba(color), 8),
        isTrue,
        reason: 'the preview should draw the simulated swerve modules',
      );
    }
  });
}

class _RenderedImage {
  final Uint8List bytes;
  final int width;
  final int height;

  const _RenderedImage(this.bytes, this.width, this.height);
}

Future<_RenderedImage> _render(PathPainter painter) async {
  const width = 600;
  final height =
      (painter.fieldImage.defaultSize.height /
              painter.fieldImage.defaultSize.width *
              width)
          .round();
  final recorder = ui.PictureRecorder();
  painter.paint(Canvas(recorder), Size(width.toDouble(), height.toDouble()));
  final picture = recorder.endRecording();
  final image = await picture.toImage(width, height);
  final data = await image.toByteData(format: ui.ImageByteFormat.rawRgba);
  picture.dispose();
  image.dispose();
  return _RenderedImage(data!.buffer.asUint8List(), width, height);
}

bool _hasDifferenceNear(
  _RenderedImage before,
  _RenderedImage after,
  Offset center, {
  required int radius,
}) {
  final minX = (center.dx.floor() - radius).clamp(0, before.width - 1);
  final maxX = (center.dx.ceil() + radius).clamp(0, before.width - 1);
  final minY = (center.dy.floor() - radius).clamp(0, before.height - 1);
  final maxY = (center.dy.ceil() + radius).clamp(0, before.height - 1);
  for (var y = minY; y <= maxY; y++) {
    for (var x = minX; x <= maxX; x++) {
      final offset = (y * before.width + x) * 4;
      for (var channel = 0; channel < 4; channel++) {
        if (before.bytes[offset + channel] != after.bytes[offset + channel]) {
          return true;
        }
      }
    }
  }
  return false;
}

bool _containsColorNear(
  _RenderedImage image,
  Offset center,
  List<int> color,
  int radius,
) {
  for (var yOffset = -radius; yOffset <= radius; yOffset++) {
    for (var xOffset = -radius; xOffset <= radius; xOffset++) {
      final x = (center.dx.round() + xOffset).clamp(0, image.width - 1);
      final y = (center.dy.round() + yOffset).clamp(0, image.height - 1);
      final offset = (y * image.width + x) * 4;
      var matches = true;
      for (var channel = 0; channel < 4; channel++) {
        if (image.bytes[offset + channel] != color[channel]) {
          matches = false;
          break;
        }
      }
      if (matches) {
        return true;
      }
    }
  }
  return false;
}

List<int> _rgba(Color color) {
  final value = color.toARGB32();
  return [
    (value >> 16) & 0xFF,
    (value >> 8) & 0xFF,
    value & 0xFF,
    (value >> 24) & 0xFF,
  ];
}

List<int> _premultipliedRgba(Color color) {
  final rgba = _rgba(color);
  final alpha = rgba[3] / 255;
  return [
    (rgba[0] * alpha).round(),
    (rgba[1] * alpha).round(),
    (rgba[2] * alpha).round(),
    rgba[3],
  ];
}
