import 'dart:ui';

import 'package:file/memory.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/auto/pathplanner_auto.dart';
import 'package:pathplanner/config/dc_motor.dart';
import 'package:pathplanner/config/robot_config.dart';
import 'package:pathplanner/path/graph.dart';
import 'package:pathplanner/path/path.dart' as path_model;
import 'package:pathplanner/path/simulation/auto_simulator.dart';
import 'package:pathplanner/path/simulation/path_simulator.dart';
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/path/waypoint.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';

void main() {
  final config = RobotConfig(
    massKG: 74,
    moi: 6.8,
    bumperSize: const Size(0.9, 0.9),
    bumperOffset: const Translation2d(),
    moduleConfig: ModuleConfig(
      wheelRadiusMeters: 0.048,
      driveMotor: DCMotor.getKrakenX60(1).withReduction(5.14),
      driveCurrentLimit: 60,
      wheelCOF: 1.2,
    ),
    moduleLocations: const [
      Translation2d(0.273, 0.273),
      Translation2d(0.273, -0.273),
      Translation2d(-0.273, 0.273),
      Translation2d(-0.273, -0.273),
    ],
    holonomic: true,
  );
  final robot = PathRobotConfigSnapshot.fromRobotConfig(config);
  const start = Pose2d(Translation2d(-0.5, 0.1), Rotation2d());

  path_model.Path path(
    String name,
    List<double> positions,
    List<(int, int)> edges,
  ) {
    final nodes = [
      for (final x in positions)
        path_model.PathNode(
          waypoint: PoseWaypoint(
            position: Translation2d(x, 0),
            rotation: const Rotation2d(),
          ),
          editorPosition: Offset.zero,
        ),
    ];
    return path_model.Path(
      name: name,
      nodes: nodes,
      branches: [
        for (final (from, to) in edges)
          path_model.PathBranch(
            sourceId: nodes[from].id,
            targetId: nodes[to].id,
            events: [path_model.BranchEvent(name: 'Halfway', position: 0.5)],
          ),
      ],
      fs: MemoryFileSystem(),
      pathDir: '/paths',
    );
  }

  PathAutoNode drive(String id, String name) =>
      PathAutoNode(id: id, pathName: name, editorPosition: Offset.zero);
  ExternalCommandAutoNode wait(String id, double seconds) =>
      ExternalCommandAutoNode(
        id: id,
        previewDelaySeconds: seconds,
        editorPosition: Offset.zero,
      );
  AutoBranch edge(String from, String to, {double? distance}) => AutoBranch(
    sourceId: from,
    targetId: to,
    transition: distance == null
        ? const FinishedTransition()
        : ConditionTransition(previewDistanceMeters: distance),
  );
  Future<List<PathSimulationResult>> preview(
    List<AutoNode> nodes,
    List<AutoBranch> branches, {
    List<path_model.Path> paths = const [],
    Map<String, PathSimulationResult> choreoTrajectories = const {},
    Set<String>? selected,
  }) => AutoSimulator.simulateAutoInBackground(
    PathPlannerAuto(
      name: 'Auto',
      nodes: nodes,
      branches: branches,
      fs: MemoryFileSystem(),
      autoDir: '/autos',
      startingPose: start,
    ),
    paths,
    selected ?? nodes.map((node) => node.id).toSet(),
    config,
    choreoTrajectories: choreoTrajectories,
  );

  final recording = PathSimulationResult([
    for (final (time, pose) in const [
      (0.0, Pose2d(Translation2d(0, 1), Rotation2d(0.5))),
      (0.125, Pose2d(Translation2d(1, 2), Rotation2d(1))),
      (1.5, Pose2d(Translation2d(2, 0), Rotation2d())),
    ])
      PathSimulationSample(
        timeSeconds: time,
        state: PathSimulationState.atRest(pose),
        isChoreo: true,
      ),
  ]);

  test(
    'Choreo plays the recorded samples in place of the preview delay',
    () async {
      final node = wait('cmd', 8)..choreoTrajectory = 'Drive.traj';
      final recorded = (await preview(
        [node],
        [],
        choreoTrajectories: {'Drive.traj': recording},
      )).single;
      expect(recorded.toMap(), recording.toMap());
      final halfway = recorded.sampleAt(0.0625).pose;
      expect(halfway.translation, const Translation2d(0.5, 1.5));
      expect(halfway.rotation, const Rotation2d(0.75));

      final missing = (await preview([node], [])).single;
      expect(missing.totalTimeSeconds, 8);
      expect(missing.terminalState.pose, start);
    },
  );

  test('recordings and delays play without a valid drivetrain model', () async {
    final auto = PathPlannerAuto(
      name: 'Drive and wait',
      nodes: [
        wait('drive', 8)..choreoTrajectory = 'Drive.traj',
        wait('hold', 1),
      ],
      branches: [edge('drive', 'hold')],
      fs: MemoryFileSystem(),
      autoDir: '/autos',
    );
    final unconfigured = RobotConfig(
      massKG: 0,
      moi: 0,
      bumperSize: config.bumperSize,
      bumperOffset: config.bumperOffset,
      moduleConfig: config.moduleConfig,
      moduleLocations: const [],
      holonomic: true,
    );
    final route = (await AutoSimulator.simulateAutoInBackground(
      auto,
      const [],
      {'drive', 'hold'},
      unconfigured,
      choreoTrajectories: {'Drive.traj': recording},
    )).single;
    expect(route.totalTimeSeconds, 2.5);
    expect(
      route.sampleAt(2).pose.translation,
      recording.terminalState.pose.translation,
    );
  });

  test('Choreo keeps preceding waits still and hands its last pose to both branches', () async {
    final next = path('Next', [2, 4], [(0, 1)]);
    final routes = await preview(
      [
        wait('wait', 2),
        wait('cmd', 0)..choreoTrajectory = 'Drive.traj',
        drive('path', 'Next'),
        wait('hold', 1),
      ],
      [
        edge('wait', 'cmd'),
        edge('cmd', 'path'),
        edge('cmd', 'hold', distance: 1),
      ],
      paths: [next],
      choreoTrajectories: {'Drive.traj': recording},
    );
    expect(routes, hasLength(2));
    for (final route in routes) {
      final restored = PathSimulationResult.fromMap(route.toMap());
      expect(restored.sampleAt(1.99).isChoreo, isFalse);
      expect(restored.sampleAt(2.5).isChoreo, isTrue);
      expect(restored.sampleAt(3.6).isChoreo, isFalse);
      expect(restored.sampleAt(1.99).pose.translation, start.translation);
      expect(
        restored.sampleAt(2).stateBeforeJump!.pose.translation,
        start.translation,
      );
      for (final sample in recording.samples) {
        final actual = restored.sampleAt(2 + sample.timeSeconds);
        expect(actual.pose.translation, sample.pose.translation);
        expect(actual.pose.rotation, sample.pose.rotation);
      }
    }
    final resumed = PathSimulator.simulateTraversal(
      PathSimulator.previewTraversals(next).single,
      robot,
      startingState: recording.terminalState,
    ).single.simulation;
    expect(routes.first.totalTimeSeconds, 3.5 + resumed.totalTimeSeconds);
    expect(
      routes.first.branchEventMarkers.single.timeSeconds,
      3.5 + resumed.branchEventMarkers.single.timeSeconds,
    );
    expect(routes.last.totalTimeSeconds, 4.5);
    expect(
      routes.last.terminalState.pose.translation,
      recording.terminalState.pose.translation,
    );
  });

  test('a repeated path starts at the previous terminal state and preserves event times', () async {
    final route = path('Drive', [0, 2], [(0, 1)]);
    final trace = (await preview(
      [drive('a', 'Drive'), drive('b', 'Drive')],
      [edge('a', 'b')],
      paths: [route],
    )).single;
    final traversal = PathSimulator.previewTraversals(route).single;
    final first = PathSimulator.simulateTraversal(
      traversal,
      robot,
      startingState: PathSimulationState.atRest(start),
    ).single.simulation;
    final second = PathSimulator.simulateTraversal(
      traversal,
      robot,
      startingState: first.terminalState,
    ).single.simulation;
    expect(trace.samples.first.pose, start);
    expect(
      trace.totalTimeSeconds,
      first.totalTimeSeconds + second.totalTimeSeconds,
    );
    expect(
      trace.samples.length,
      first.samples.length + second.samples.length - 1,
    );
    expect(
      trace.samples[first.samples.length].state.toMap(),
      second.samples[1].state.toMap(),
    );
    expect(trace.branchEventMarkers.map((marker) => marker.timeSeconds), [
      first.branchEventMarkers.single.timeSeconds,
      first.totalTimeSeconds + second.branchEventMarkers.single.timeSeconds,
    ]);
  });

  test('forks within referenced paths multiply across a diamond and a repeated path', () async {
    final fork = path('Fork', [0, 1, 2], [(0, 1), (0, 2)]);
    final nodes = [
      drive('a', 'Fork'),
      wait('b', 0.7),
      wait('c', 1.5),
      drive('d', 'Fork'),
    ];
    final branches = [
      edge('a', 'b'),
      edge('a', 'c', distance: 0),
      edge('b', 'd'),
      edge('c', 'd'),
    ];
    final routes = await preview(nodes, branches, paths: [fork]);
    expect(routes, hasLength(8));
    expect(routes.map((r) => r.branchEventMarkers.length), everyElement(2));
    final partial = await preview(
      nodes,
      branches,
      paths: [fork],
      selected: {'a', 'b'},
    );
    expect(partial, hasLength(2));
    expect(partial.map((r) => r.branchEventMarkers.length), everyElement(1));
    expect(routes.map((r) => r.samples.first.pose), everyElement(start));
  });

  test('a conditional exit during final approach preserves velocity through a zero delay', () async {
    // The route starts near its leaf, then travels out and returns to it.
    final loop = path('Loop', [0, 3, 0], [(0, 1), (1, 2)]);
    final outgoing = path('Continue', [-1, -2], [(0, 1)]);
    final edges = [edge('a', 'cmd', distance: 1), edge('cmd', 'b')];
    final nodes = [drive('a', 'Loop'), wait('cmd', 0), drive('b', 'Continue')];
    final traces = await preview(nodes, edges, paths: [loop, outgoing]);
    final trace = traces.single;
    final exit = PathSimulator.simulateTraversal(
      PathSimulator.previewTraversals(loop).single,
      robot,
      startingState: PathSimulationState.atRest(start),
      handoffDistances: {1},
    ).single.simulation;
    expect(exit.samples.map((s) => s.pose.x), contains(greaterThan(2.5)));
    expect(exit.terminalState.pose.x, inInclusiveRange(0.8, 1));
    expect(exit.terminalState.robotRelativeSpeeds.linearVel, greaterThan(0));
    expect(
      trace.samples[exit.samples.length - 1].state.toMap(),
      exit.terminalState.toMap(),
    );
    final resumed = PathSimulator.simulateTraversal(
      PathSimulator.previewTraversals(outgoing).single,
      robot,
      startingState: exit.terminalState,
    ).single.simulation;
    expect(
      trace.samples[exit.samples.length].state.toMap(),
      resumed.samples[1].state.toMap(),
    );

    (nodes[1] as ExternalCommandAutoNode).previewDelaySeconds = 1.75;
    final delayed = (await preview(
      nodes,
      edges,
      paths: [loop, outgoing],
    )).single;
    for (final offset in [0.0, 0.5, 1.75]) {
      final sample = delayed.sampleAt(exit.totalTimeSeconds + offset);
      expect(sample.pose.translation, exit.terminalState.pose.translation);
      expect(sample.pose.rotation, exit.terminalState.pose.rotation);
      expect(sample.robotRelativeSpeeds.linearVel, 0);
      expect(sample.robotRelativeSpeeds.omega, 0);
      expect(
        sample.moduleStates.map((m) => m.speedMetersPerSecond),
        everyElement(0),
      );
    }
    final stopped = delayed.samples[exit.samples.length - 1].state;
    expect(
      stopped.moduleStates.map((m) => m.angle),
      exit.terminalState.moduleStates.map((m) => m.angle),
    );
    final restarted = PathSimulator.simulateTraversal(
      PathSimulator.previewTraversals(outgoing).single,
      robot,
      startingState: stopped,
    ).single.simulation;
    expect(
      delayed.totalTimeSeconds,
      exit.totalTimeSeconds + 1.75 + restarted.totalTimeSeconds,
    );
  });

  test(
    'parallel edges use their own handoff distance or normal completion',
    () async {
      final source = path('Source', [0, 4], [(0, 1)]);
      final routes = await preview(
        [drive('a', 'Source'), wait('b', 0)],
        [
          edge('a', 'b', distance: 2),
          edge('a', 'b', distance: 0),
          edge('a', 'b'),
        ],
        paths: [source],
      );
      expect(routes, hasLength(3));
      expect(routes[0].terminalState.pose.x, inInclusiveRange(2, 2.2));
      expect(routes[1].terminalState.pose.x, closeTo(4, 0.2));
      expect(routes[1].totalTimeSeconds, routes[2].totalTimeSeconds);
      expect(routes[0].totalTimeSeconds, lessThan(routes[1].totalTimeSeconds));
    },
  );

  test('missing paths and stalled leaves do not discard valid siblings or earlier exits', () async {
    final blocked = path('Blocked', [0, 2], [(0, 1)]);
    final leaf = blocked.nodes.last.waypoint as PoseWaypoint;
    leaf.rotation = Rotation2d.fromDegrees(90);
    leaf.maxAngularVelocity = 0;
    final routes = await preview(
      [
        wait('root', 0),
        drive('blocked', 'Blocked'),
        drive('missing', 'Gone'),
        wait('early', 0),
        wait('end', 0),
        wait('sibling', 2),
      ],
      [
        edge('root', 'blocked'),
        edge('root', 'missing', distance: 1),
        edge('root', 'sibling', distance: 1),
        edge('blocked', 'early', distance: 0.5),
        edge('blocked', 'end'),
      ],
      paths: [blocked],
    );
    expect(routes, hasLength(2));
    expect(routes.first.terminalState.pose.x, inInclusiveRange(1.5, 1.7));
    expect(routes.last.totalTimeSeconds, 2);
    expect(routes.last.terminalState.pose, start);
    expect(await preview([drive('a', 'Missing')], []), isEmpty);
  });

  test('selected roots and commands preview without a path', () async {
    final nodes = [wait('A', 0), wait('B', 1.25), wait('C', 0.5)];
    final branches = [edge('B', 'C', distance: 20)];
    expect(await preview(nodes, branches, selected: {}), isEmpty);
    expect(await preview(nodes, branches, selected: {'C'}), isEmpty);
    final zero = (await preview(nodes, branches, selected: {'A'})).single;
    expect(zero.totalTimeSeconds, 0);
    expect(zero.terminalState.pose, start);
    final hold = (await preview(nodes, branches, selected: {'B', 'C'})).single;
    expect(hold.samples.map((s) => s.timeSeconds), [0, 1.25, 1.75]);
    expect(hold.samples.map((s) => s.pose), everyElement(start));
  });

  test(
    'rounded delay boundaries and overflowing sibling durations are isolated',
    () async {
      final routes = await preview(
        [
          wait('a', 2),
          wait('tiny', 1e-20),
          wait('huge', double.maxFinite),
          wait('overflow', double.maxFinite),
        ],
        [
          edge('a', 'tiny'),
          edge('a', 'huge', distance: 2),
          edge('huge', 'overflow'),
        ],
      );
      expect(routes, hasLength(1));
      expect(routes.single.samples.map((s) => s.timeSeconds), [0, 2]);
    },
  );
}
