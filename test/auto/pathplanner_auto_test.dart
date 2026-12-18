import 'dart:convert';

import 'package:file/memory.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/path/graph.dart';
import 'package:pathplanner/path/path.dart' as path_model;
import 'package:pathplanner/auto/pathplanner_auto.dart' as path_auto;
import 'package:pathplanner/path/waypoint.dart';
import 'package:pathplanner/services/project_condition_registry.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';

const _nodeA = '11111111-1111-4111-8111-111111111111';
const _nodeB = '22222222-2222-4222-8222-222222222222';
const _nodeC = '33333333-3333-4333-8333-333333333333';
const _branchA = 'aaaaaaaa-aaaa-4aaa-8aaa-aaaaaaaaaaaa';
const _branchB = 'bbbbbbbb-bbbb-4bbb-8bbb-bbbbbbbbbbbb';
const _branchC = 'cccccccc-cccc-4ccc-8ccc-cccccccccccc';

void main() {
  late MemoryFileSystem fs;

  setUp(() {
    fs = MemoryFileSystem();
    ProjectConditionRegistry.clear();
  });

  path_auto.PathAutoNode node(String id, String? pathName, {double y = 0}) =>
      path_auto.PathAutoNode(
        id: id,
        pathName: pathName,
        editorPosition: Offset(80, y),
      );

  path_auto.PathPlannerAuto auto({
    List<path_auto.AutoNode>? nodes,
    List<path_auto.AutoBranch>? branches,
    String name = 'Test Auto',
    String? folder,
    String sourceVersion = path_auto.fileVersion,
    Pose2d startingPose = const Pose2d(Translation2d(), Rotation2d()),
    bool initialized = false,
  }) => path_auto.PathPlannerAuto(
    name: name,
    nodes: nodes ?? [node(_nodeA, 'First'), node(_nodeB, 'Second', y: 300)],
    branches:
        branches ??
        [
          path_auto.AutoBranch(
            id: _branchA,
            sourceId: _nodeA,
            targetId: _nodeB,
            transition: const FinishedTransition(),
          ),
        ],
    autoDir: '/autos',
    fs: fs,
    folder: folder,
    sourceVersion: sourceVersion,
    startingPose: startingPose,
    startingPoseInitialized: initialized,
  );

  test('external commands survive save, reload, duplication and snapshots', () {
    final external = path_auto.ExternalCommandAutoNode(
      id: _nodeB,
      commandName: 'Intake.Start',
      choreoTrajectory: 'Intake run.traj',
      previewDelaySeconds: 1.375,
      editorPosition: const Offset(80, 300),
      events: ['started'],
    );
    final graph = auto(nodes: [node(_nodeA, 'First'), external]);
    graph.saveFile();
    final restored = path_auto.PathPlannerAuto.fromJson(
      jsonDecode(fs.file('/autos/Test Auto.auto').readAsStringSync()),
      graph.name,
      '/autos',
      fs,
    );
    expect(restored, graph);
    expect(restored.nodes.last, external);
    expect(restored.choreoTrajectoryNames, {'Intake run.traj'});
    expect(
      (restored.nodes.last as path_auto.ExternalCommandAutoNode)
          .previewDelaySeconds,
      1.375,
    );
    expect(graph.getAllPathNames(), ['First']);
    final snapshot = graph.snapshotGraph();
    final duplicate = graph.duplicate('Copy');
    external.choreoTrajectory = null;
    expect(external, isNot(restored.nodes.last));
    expect(duplicate.choreoTrajectoryNames, {'Intake run.traj'});
    external.commandName = 'Changed';
    external.previewDelaySeconds = 3;
    external.events.add('later');
    expect(
      (duplicate.nodes.last as path_auto.ExternalCommandAutoNode).commandName,
      'Intake.Start',
    );
    expect(
      (duplicate.nodes.last as path_auto.ExternalCommandAutoNode)
          .previewDelaySeconds,
      1.375,
    );
    graph.restoreGraph(snapshot);
    expect(graph.choreoTrajectoryNames, {'Intake run.traj'});
    expect(
      (graph.nodes.last as path_auto.ExternalCommandAutoNode).commandName,
      'Intake.Start',
    );
    expect(graph.nodes.last.events, ['started']);
    expect(
      (graph.nodes.last as path_auto.ExternalCommandAutoNode)
          .previewDelaySeconds,
      1.375,
    );
    expect(graph.branches.single.targetId, external.id);
  });

  test(
    'external nodes without Choreo previews keep the original file shape',
    () {
      final node = path_auto.ExternalCommandAutoNode(
        editorPosition: Offset.zero,
      );
      final json = node.toJson();
      expect(json, isNot(contains('choreoTrajectory')));
      expect(
        path_auto.ExternalCommandAutoNode.fromJson(json).choreoTrajectory,
        isNull,
      );
      expect(
        () => path_auto.AutoNode.fromJson({...json, 'choreoTrajectory': 123}),
        throwsFormatException,
      );
    },
  );

  test('command preview delay defaults to zero and rejects invalid values', () {
    final node = path_auto.ExternalCommandAutoNode(editorPosition: Offset.zero);
    final oldJson = node.toJson()..remove('previewDelaySeconds');
    final restored = path_auto.ExternalCommandAutoNode.fromJson(oldJson);
    expect(restored.previewDelaySeconds, 0);
    expect(node.previewDelaySeconds, 0);
    for (final invalid in [-0.1, double.nan, double.infinity]) {
      expect(() => node.previewDelaySeconds = invalid, throwsArgumentError);
      expect(
        () => path_auto.ExternalCommandAutoNode(
          editorPosition: Offset.zero,
          previewDelaySeconds: invalid,
        ),
        throwsArgumentError,
      );
    }
    for (final invalid in [-1, '1', null, double.nan, double.infinity]) {
      expect(
        () => path_auto.ExternalCommandAutoNode.fromJson({
          ...oldJson,
          'previewDelaySeconds': invalid,
        }),
        throwsFormatException,
      );
    }
    expect(node, restored);
    node.previewDelaySeconds = 1;
    expect(node, isNot(restored));
  });

  test(
    'node preview choices round-trip and default off in older autos',
    () async {
      final root = node(_nodeA, 'First');
      final external = path_auto.ExternalCommandAutoNode(
        id: _nodeB,
        commandName: 'Intake',
        previewDelaySeconds: 0.5,
        editorPosition: Offset.zero,
      );
      final graph = auto(nodes: [root, external]);
      for (final node in graph.nodes) {
        expect(node.previewEnabled, isFalse);
        final oldJson = node.toJson()..remove('previewEnabled');
        expect(path_auto.AutoNode.fromJson(oldJson).previewEnabled, isFalse);
        expect(
          () => path_auto.AutoNode.fromJson({...oldJson, 'previewEnabled': 1}),
          throwsFormatException,
        );
        final original = node.clone();
        node.previewEnabled = true;
        expect(node, isNot(original));
      }
      graph.saveFile();
      final restored = (await path_auto.PathPlannerAuto.loadAllAutosInDir(
        '/autos',
        fs,
      )).single;
      expect(restored.nodes.map((node) => node.previewEnabled), [true, true]);
      expect(restored, graph);

      final snapshot = graph.snapshotGraph();
      final copy = graph.duplicate('Copy');
      for (final node in graph.nodes) {
        node.previewEnabled = false;
      }
      expect(copy.nodes.map((node) => node.previewEnabled), [true, true]);
      graph.restoreGraph(snapshot);
      expect(graph.nodes.map((node) => node.previewEnabled), [true, true]);
      graph.nodes.last.previewEnabled = false;
      graph.saveFile();
      final mixed = (await path_auto.PathPlannerAuto.loadAllAutosInDir(
        '/autos',
        fs,
      )).single;
      expect(mixed.nodes.map((node) => node.previewEnabled), [true, false]);
    },
  );

  test('external command names must be strings and may be empty drafts', () {
    final external = path_auto.ExternalCommandAutoNode(
      editorPosition: Offset.zero,
    );
    expect(path_auto.AutoNode.fromJson(external.toJson()), external);
    for (final invalid in [
      null,
      42,
      ['name'],
    ]) {
      expect(
        () => path_auto.AutoNode.fromJson({
          ...external.toJson(),
          'commandName': invalid,
        }),
        throwsFormatException,
      );
    }
  });

  path_model.Path posePath(
    String name,
    Translation2d position, {
    Rotation2d rotation = const Rotation2d(),
    bool multipleRoots = false,
  }) {
    final first = path_model.PathNode(
      id: '91111111-1111-4111-8111-111111111111',
      waypoint: PoseWaypoint(position: position, rotation: rotation),
      editorPosition: const Offset(0, 0),
    );
    final second = path_model.PathNode(
      id: '92222222-2222-4222-8222-222222222222',
      waypoint: TranslationWaypoint(position: const Translation2d(4, 5)),
      editorPosition: const Offset(0, 200),
    );
    return path_model.Path(
      name: name,
      nodes: [first, second],
      branches: multipleRoots
          ? []
          : [
              path_model.PathBranch(
                id: '9aaaaaaa-aaaa-4aaa-8aaa-aaaaaaaaaaaa',
                sourceId: first.id,
                targetId: second.id,
              ),
            ],
      pathDir: '/paths',
      fs: fs,
    );
  }

  Map<String, dynamic> validJson() => auto().toJson();

  test(
    'event lists round-trip, clone independently, and support project edits',
    () {
      final original = auto();
      original.nodes.first.events = ['Intake', 'Intake'];
      original.branches.first.events = ['Score'];
      final loaded = path_auto.PathPlannerAuto.fromJson(
        original.toJson(),
        original.name,
        '/autos',
        fs,
      );
      expect(loaded, original);
      final snapshot = original.snapshotGraph();
      final copy = original.duplicate('Copy');
      original.nodes.first.events.clear();
      original.branches.first.events.clear();
      expect(copy.nodes.first.events, ['Intake', 'Intake']);
      expect(copy.branches.first.events, ['Score']);
      original.restoreGraph(snapshot);
      expect(original.nodes.first.events, ['Intake', 'Intake']);
      expect(original.branches.first.events, ['Score']);
      expect(original.replaceEventName('Intake', 'Score'), isTrue);
      expect(original.nodes.first.events, ['Score', 'Score']);
      expect(original.replaceEventName('Score', null), isTrue);
      expect(original.nodes.first.events, isEmpty);
      expect(original.branches.first.events, isEmpty);
    },
  );

  test(
    'older autos default to empty events and malformed events are rejected',
    () {
      final json = validJson();
      for (final node in json['nodes']) {
        node.remove('events');
      }
      for (final branch in json['branches']) {
        branch.remove('events');
      }
      final loaded = path_auto.PathPlannerAuto.fromJson(
        json,
        'Old',
        '/autos',
        fs,
      );
      expect(loaded.nodes.first.events, isEmpty);
      expect(loaded.branches.first.events, isEmpty);
      for (final invalid in [
        42,
        [''],
        [true],
        ['valid', null],
      ]) {
        for (final section in ['nodes', 'branches']) {
          final malformed = validJson();
          malformed[section][0]['events'] = invalid;
          expect(
            () => path_auto.PathPlannerAuto.fromJson(
              malformed,
              'Invalid',
              '/autos',
              fs,
            ),
            throwsFormatException,
          );
        }
      }
    },
  );

  group('auto graph model', () {
    test('new autos are empty and valid', () {
      final empty = path_auto.PathPlannerAuto.defaultAuto(
        autoDir: '/autos',
        fs: fs,
      );

      expect(empty.nodes, isEmpty);
      expect(empty.branches, isEmpty);
      expect(empty.diagnostics.hardErrors, isEmpty);
      expect(empty.diagnostics.draftWarnings, isEmpty);
      expect(empty.toJson(), isNot(contains('command')));
    });

    test(
      'round trips nodes, branches, layout, pose, folder, and future version',
      () {
        final original = auto(
          nodes: [
            node(_nodeA, 'First'),
            node(_nodeB, 'Second', y: 250),
            node(_nodeC, null, y: 500),
          ],
          branches: [
            path_auto.AutoBranch(
              id: _branchA,
              sourceId: _nodeA,
              targetId: _nodeB,
              transition: const FinishedTransition(),
            ),
            path_auto.AutoBranch(
              id: _branchB,
              sourceId: _nodeB,
              targetId: _nodeC,
              transition: ConditionTransition(conditionName: 'ready'),
            ),
          ],
          sourceVersion: '2029.1.0-beta.2',
          folder: 'Playoffs',
          startingPose: Pose2d(
            const Translation2d(2.5, 6.5),
            Rotation2d.fromDegrees(45),
          ),
          initialized: true,
        );

        final json = original.toJson();
        final restored = path_auto.PathPlannerAuto.fromJson(
          json,
          original.name,
          '/autos',
          fs,
        );

        expect(
          json.keys,
          unorderedEquals([
            'version',
            'nodes',
            'branches',
            'startingPose',
            'startingPoseInitialized',
            'folder',
          ]),
        );
        expect(restored, original);
        expect(restored.version, '2029.1.0-beta.2');
        expect(ProjectConditionRegistry.conditions, contains('ready'));
      },
    );

    test(
      'supports parallel condition branches and finished plus condition',
      () {
        final graph = auto(
          branches: [
            path_auto.AutoBranch(
              id: _branchA,
              sourceId: _nodeA,
              targetId: _nodeB,
              transition: const FinishedTransition(),
            ),
            path_auto.AutoBranch(
              id: _branchB,
              sourceId: _nodeA,
              targetId: _nodeB,
              transition: ConditionTransition(conditionName: 'fast'),
            ),
            path_auto.AutoBranch(
              id: _branchC,
              sourceId: _nodeA,
              targetId: _nodeB,
              transition: ConditionTransition(conditionName: 'safe'),
            ),
          ],
        );

        expect(graph.diagnostics.hardErrors, isEmpty);
        expect(graph.rootNodes.map((node) => node.id), [_nodeA]);
        expect(graph.leafNodes.map((node) => node.id), [_nodeB]);
      },
    );

    test('multiple roots and disconnected nodes are saveable drafts', () {
      final draft = auto(branches: []);

      expect(draft.diagnostics.hardErrors, isEmpty);
      expect(draft.diagnostics.draftWarnings, isNotEmpty);
      expect(() => draft.toJson(), returnsNormally);
      expect(
        path_auto.PathPlannerAuto.fromJson(
          draft.toJson(),
          draft.name,
          '/autos',
          fs,
        ).diagnostics.draftWarnings,
        isNotEmpty,
      );
    });

    test('unset conditions and path names are configuration warnings', () {
      final draft = auto(
        nodes: [node(_nodeA, null), node(_nodeB, 'Missing', y: 300)],
        branches: [
          path_auto.AutoBranch(
            id: _branchA,
            sourceId: _nodeA,
            targetId: _nodeB,
          ),
        ],
      );

      expect(draft.diagnostics.configurationWarnings, hasLength(2));
      expect(
        draft.getDiagnostics(paths: const []).configurationWarnings,
        hasLength(3),
      );
      expect(() => draft.toJson(), returnsNormally);
    });

    test('branch helpers reject cycles and duplicate finished transitions', () {
      final graph = auto();

      expect(
        graph.addBranch(
          path_auto.AutoBranch(
            id: _branchB,
            sourceId: _nodeA,
            targetId: _nodeB,
            transition: const FinishedTransition(),
          ),
        ),
        isFalse,
      );
      expect(
        graph.addBranch(
          path_auto.AutoBranch(
            id: _branchB,
            sourceId: _nodeB,
            targetId: _nodeA,
            transition: ConditionTransition(conditionName: 'back'),
          ),
        ),
        isFalse,
      );
      expect(graph.removeBranch(_branchA), isTrue);
      expect(
        graph.addBranch(
          path_auto.AutoBranch(
            id: _branchB,
            sourceId: _nodeA,
            targetId: _nodeB,
            transition: const FinishedTransition(),
          ),
        ),
        isTrue,
      );
    });

    test('auto can return to empty and snapshots are deep copies', () {
      final graph = auto();
      final snapshot = graph.snapshotGraph();

      expect(graph.removeNode(_nodeA), isTrue);
      expect(graph.removeNode(_nodeB), isTrue);
      expect(graph.nodes, isEmpty);
      expect(graph.branches, isEmpty);
      graph.setStartingPose(
        Pose2d(const Translation2d(9, 8), Rotation2d.fromDegrees(45)),
      );

      graph.restoreGraph(snapshot);
      expect(graph.startingPose.translation, const Translation2d());
      expect(graph.startingPose.rotation, const Rotation2d());
      expect(graph.startingPoseInitialized, isFalse);
      (graph.nodes.first as path_auto.PathAutoNode).pathName = 'Changed';
      expect(
        (snapshot.nodes.first as path_auto.PathAutoNode).pathName,
        'First',
      );
      expect(
        (graph.duplicate('Copy').nodes.first as path_auto.PathAutoNode)
            .pathName,
        'Changed',
      );
    });

    test('path rename and deletion retain node occurrences', () {
      final graph = auto(
        nodes: [node(_nodeA, 'Shared'), node(_nodeB, 'Shared', y: 300)],
      );
      expect(graph.getAllPathNames(), ['Shared', 'Shared']);

      graph.updatePathName('Shared', 'Renamed');
      expect(graph.getAllPathNames(), ['Renamed', 'Renamed']);
      expect(fs.file('/autos/Test Auto.auto').existsSync(), isTrue);

      expect(graph.handleMissingPaths(['Other']), isTrue);
      expect(graph.nodes.whereType<path_auto.PathAutoNode>().length, 2);
      expect(graph.hasEmptyPathNodes(), isTrue);
      expect(graph.getAllPathNames(), isEmpty);
    });

    test('condition rename and deletion update all matching branches', () {
      final graph = auto(
        branches: [
          path_auto.AutoBranch(
            id: _branchA,
            sourceId: _nodeA,
            targetId: _nodeB,
            transition: ConditionTransition(conditionName: 'old'),
          ),
          path_auto.AutoBranch(
            id: _branchB,
            sourceId: _nodeA,
            targetId: _nodeB,
            transition: ConditionTransition(conditionName: 'old'),
          ),
        ],
      );

      expect(graph.updateConditionName('old', 'new'), isTrue);
      expect(graph.getAllConditionNames(), ['new', 'new']);
      expect(ProjectConditionRegistry.conditions, contains('new'));
      expect(graph.updateConditionName('new', null), isTrue);
      expect(graph.diagnostics.configurationWarnings, hasLength(2));
    });
  });

  group('starting pose', () {
    test('seeds once from the unique auto root and unique path root', () {
      final resolved = posePath(
        'First',
        const Translation2d(3, 4),
        rotation: Rotation2d.fromDegrees(90),
      );
      final graph = auto(nodes: [node(_nodeA, 'First')], branches: []);

      expect(graph.initializeStartingPoseFromPaths([resolved]), isTrue);
      expect(graph.startingPose.translation, const Translation2d(3, 4));
      expect(graph.startingPose.rotation.degrees, closeTo(90, 1e-9));

      (graph.nodes.single as path_auto.PathAutoNode).pathName = 'Other';
      expect(
        graph.initializeStartingPoseFromPaths([
          posePath('Other', const Translation2d(8, 9)),
        ]),
        isFalse,
      );
      expect(graph.startingPose.translation, const Translation2d(3, 4));
    });

    test('does not seed from multiple auto roots or a draft path root', () {
      final multipleAutoRoots = auto(branches: []);
      expect(
        multipleAutoRoots.initializeStartingPoseFromPaths([
          posePath('First', const Translation2d(3, 4)),
          posePath('Second', const Translation2d(5, 6)),
        ]),
        isFalse,
      );

      final graph = auto(nodes: [node(_nodeA, 'First')], branches: []);
      expect(
        graph.initializeStartingPoseFromPaths([
          posePath('First', const Translation2d(3, 4), multipleRoots: true),
        ]),
        isFalse,
      );
    });

    test('manual pose is authoritative and invalid poses are rejected', () {
      final graph = auto(nodes: [node(_nodeA, 'First')], branches: []);
      graph.setStartingPose(
        Pose2d(const Translation2d(8, 9), Rotation2d.fromDegrees(15)),
      );

      expect(
        graph.initializeStartingPoseFromPaths([
          posePath('First', const Translation2d(3, 4)),
        ]),
        isFalse,
      );
      expect(graph.startingPose.translation, const Translation2d(8, 9));
      expect(
        () => graph.setStartingPose(
          const Pose2d(Translation2d(double.nan, 0), Rotation2d()),
        ),
        throwsArgumentError,
      );
    });
  });

  group('auto schema validation', () {
    test('rejects duplicate, dangling, self-linked, and cyclic graphs', () {
      final base = validJson();
      final nodes = base['nodes'] as List;
      final branches = base['branches'] as List;

      expect(
        () => path_auto.PathPlannerAuto.fromJson(
          {
            ...base,
            'nodes': [...nodes, Map<String, dynamic>.from(nodes.first as Map)],
          },
          'Bad',
          '/autos',
          fs,
        ),
        throwsFormatException,
      );

      final dangling = Map<String, dynamic>.from(branches.first as Map)
        ..['targetId'] = _nodeC;
      expect(
        () => path_auto.PathPlannerAuto.fromJson(
          {
            ...base,
            'branches': [dangling],
          },
          'Bad',
          '/autos',
          fs,
        ),
        throwsFormatException,
      );

      final self = Map<String, dynamic>.from(branches.first as Map)
        ..['targetId'] = _nodeA;
      expect(
        () => path_auto.PathPlannerAuto.fromJson(
          {
            ...base,
            'branches': [self],
          },
          'Bad',
          '/autos',
          fs,
        ),
        throwsFormatException,
      );

      final reverse = path_auto.AutoBranch(
        id: _branchB,
        sourceId: _nodeB,
        targetId: _nodeA,
        transition: ConditionTransition(conditionName: 'back'),
      ).toJson();
      expect(
        () => path_auto.PathPlannerAuto.fromJson(
          {
            ...base,
            'branches': [...branches, reverse],
          },
          'Bad',
          '/autos',
          fs,
        ),
        throwsFormatException,
      );
    });

    test('rejects more than one finished transition from a node', () {
      final invalid = auto(
        nodes: [
          node(_nodeA, 'First'),
          node(_nodeB, 'Second'),
          node(_nodeC, 'Third'),
        ],
        branches: [
          path_auto.AutoBranch(
            id: _branchA,
            sourceId: _nodeA,
            targetId: _nodeB,
            transition: const FinishedTransition(),
          ),
        ],
      ).toJson();
      (invalid['branches'] as List).add(
        path_auto.AutoBranch(
          id: _branchB,
          sourceId: _nodeA,
          targetId: _nodeC,
          transition: const FinishedTransition(),
        ).toJson(),
      );

      expect(
        () => path_auto.PathPlannerAuto.fromJson(invalid, 'Bad', '/autos', fs),
        throwsFormatException,
      );
    });

    test(
      'rejects malformed node/transition/pose payloads and unknown types',
      () {
        final base = validJson();
        final malformed = jsonDecode(jsonEncode(base)) as Map<String, dynamic>;
        ((malformed['nodes'] as List).first
            as Map<String, dynamic>)['editorPosition'] = {
          'x': double.nan,
          'y': 0,
        };
        expect(
          () => path_auto.PathPlannerAuto.fromJson(
            malformed,
            'Bad',
            '/autos',
            fs,
          ),
          throwsFormatException,
        );

        final unknownNode =
            jsonDecode(jsonEncode(base)) as Map<String, dynamic>;
        ((unknownNode['nodes'] as List).first as Map<String, dynamic>)['type'] =
            'wait';
        expect(
          () => path_auto.PathPlannerAuto.fromJson(
            unknownNode,
            'Bad',
            '/autos',
            fs,
          ),
          throwsFormatException,
        );

        final unknownTransition =
            jsonDecode(jsonEncode(base)) as Map<String, dynamic>;
        ((unknownTransition['branches'] as List).first
            as Map<String, dynamic>)['transition'] = {
          'type': 'distance',
          'distanceMeters': 1,
        };
        expect(
          () => path_auto.PathPlannerAuto.fromJson(
            unknownTransition,
            'Bad',
            '/autos',
            fs,
          ),
          throwsFormatException,
        );

        expect(
          () => path_auto.PathPlannerAuto.fromJson(
            {
              ...base,
              'startingPose': {
                'position': {'x': 0, 'y': 0},
                'rotation': double.infinity,
              },
            },
            'Bad',
            '/autos',
            fs,
          ),
          throwsFormatException,
        );
      },
    );

    test(
      'cleanly rejects 2027.0 command autos and accepts future versions',
      () {
        final base = validJson();
        expect(
          () => path_auto.PathPlannerAuto.fromJson(
            {
              'version': '2027.0',
              'command': {
                'type': 'sequential',
                'data': {'commands': []},
              },
            },
            'Legacy',
            '/autos',
            fs,
          ),
          throwsFormatException,
        );
        expect(
          path_auto.PathPlannerAuto.fromJson(
            {...base, 'version': '2030.2.0'},
            'Future',
            '/autos',
            fs,
          ).version,
          '2030.2.0',
        );
      },
    );
  });

  group('auto files', () {
    test('save, rename, duplicate, and delete preserve folder', () {
      final graph = auto(folder: 'Folder');
      graph.saveFile();
      expect(fs.file('/autos/Test Auto.auto').existsSync(), isTrue);

      graph.rename('Renamed');
      expect(fs.file('/autos/Test Auto.auto').existsSync(), isFalse);
      expect(fs.file('/autos/Renamed.auto').existsSync(), isTrue);
      expect(graph.duplicate('Copy').folder, 'Folder');

      graph.delete();
      expect(fs.file('/autos/Renamed.auto').existsSync(), isFalse);
    });

    test('filters Choreo and rejects legacy files without rewriting', () async {
      const choreo =
          '{"version":"old","choreoAuto":true,"command":{"broken":true}}';
      const legacy = '{"version":"2027.0","command":{}}';
      fs.file('/autos/Choreo.auto')
        ..createSync(recursive: true)
        ..writeAsStringSync(choreo);
      fs.file('/autos/Legacy.auto').writeAsStringSync(legacy);

      final loaded = await path_auto.PathPlannerAuto.loadAllAutosInDir(
        '/autos',
        fs,
      );

      expect(loaded, isEmpty);
      expect(fs.file('/autos/Choreo.auto').readAsStringSync(), choreo);
      expect(fs.file('/autos/Legacy.auto').readAsStringSync(), legacy);
    });

    test('loads accepted future files without rewriting', () async {
      final future = auto(sourceVersion: '2031.3.0');
      final source = const JsonEncoder.withIndent('  ')
          .convert(future.toJson());
      fs.file('/autos/Future.auto')
        ..createSync(recursive: true)
        ..writeAsStringSync(source);

      final loaded = await path_auto.PathPlannerAuto.loadAllAutosInDir(
        '/autos',
        fs,
      );

      expect(loaded.single.version, '2031.3.0');
      expect(fs.file('/autos/Future.auto').readAsStringSync(), source);
    });
  });
}
