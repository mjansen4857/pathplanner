import 'dart:math' as math;

import 'package:flutter/foundation.dart';
import 'package:pathplanner/path/graph.dart';
import 'package:pathplanner/path/path.dart' as path_model;
import 'package:pathplanner/path/simulation/path_follower.dart';
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/path/simulation/swerve_math.dart';
import 'package:pathplanner/path/simulation/swerve_setpoint_generator.dart';
import 'package:pathplanner/config/robot_config.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';

/// One root-to-leaf traversal used by the editor preview.
class PathSimulationPathSnapshot {
  final String name;
  final List<String> nodeIds;
  final List<String> branchIds;
  final List<List<path_model.BranchEvent>> branchEvents;
  final List<PathSimulationWaypoint> waypoints;
  final double endToleranceMeters;
  final double endAngleToleranceRadians;

  PathSimulationPathSnapshot({
    required this.name,
    required List<String> nodeIds,
    required List<String> branchIds,
    List<List<path_model.BranchEvent>>? branchEvents,
    required List<PathSimulationWaypoint> waypoints,
    required this.endToleranceMeters,
    required this.endAngleToleranceRadians,
  }) : nodeIds = List.unmodifiable(nodeIds),
       branchIds = List.unmodifiable(branchIds),
       branchEvents = List.unmodifiable(
         branchEvents == null
             ? [for (final _ in branchIds) <path_model.BranchEvent>[]]
             : [
                 for (final events in branchEvents)
                   List<path_model.BranchEvent>.unmodifiable(events),
               ],
       ),
       waypoints = List.unmodifiable(waypoints);

  factory PathSimulationPathSnapshot.fromMap(Map<String, dynamic> map) {
    return PathSimulationPathSnapshot(
      name: map['name'] as String,
      nodeIds: List<String>.from(map['nodeIds'] as List<dynamic>),
      branchIds: List<String>.from(map['branchIds'] as List<dynamic>),
      branchEvents: (map['branchEvents'] as List?)
          ?.map(path_model.BranchEvent.listFromJson)
          .toList(),
      waypoints: (map['waypoints'] as List<dynamic>)
          .map(
            (waypoint) => PathSimulationWaypoint.fromMap(
              Map<String, dynamic>.from(waypoint as Map),
            ),
          )
          .toList(growable: false),
      endToleranceMeters: (map['endToleranceMeters'] as num).toDouble(),
      endAngleToleranceRadians: (map['endAngleToleranceRadians'] as num)
          .toDouble(),
    );
  }

  Map<String, dynamic> toMap() => {
    'name': name,
    'nodeIds': nodeIds,
    'branchIds': branchIds,
    'branchEvents': [
      for (final events in branchEvents)
        [for (final event in events) event.toJson()],
    ],
    'waypoints': waypoints
        .map((waypoint) => waypoint.toMap())
        .toList(growable: false),
    'endToleranceMeters': endToleranceMeters,
    'endAngleToleranceRadians': endAngleToleranceRadians,
  };
}

/// A simulated traversal paired with the graph IDs that produced it.
class PathSimulatedTraversal {
  final PathSimulationPathSnapshot path;
  final PathSimulationResult simulation;

  const PathSimulatedTraversal({required this.path, required this.simulation});

  factory PathSimulatedTraversal.fromMap(Map<String, dynamic> map) {
    return PathSimulatedTraversal(
      path: PathSimulationPathSnapshot.fromMap(
        Map<String, dynamic>.from(map['path'] as Map),
      ),
      simulation: PathSimulationResult.fromMap(
        Map<String, dynamic>.from(map['simulation'] as Map),
      ),
    );
  }

  String get leafNodeId => path.nodeIds.last;

  Map<String, dynamic> toMap() => {
    'path': path.toMap(),
    'simulation': simulation.toMap(),
  };
}

typedef PreviewRouteTime = ({int routeIndex, double seconds});

/// All simulations that begin together for a path graph.
class PathGraphSimulationResult {
  final List<PathSimulatedTraversal> simulatedTraversals;

  PathGraphSimulationResult(
    Iterable<PathSimulatedTraversal> simulatedTraversals,
  ) : simulatedTraversals = List.unmodifiable(simulatedTraversals) {
    if (this.simulatedTraversals.isEmpty) {
      throw ArgumentError('A graph simulation requires at least one traversal');
    }
  }

  factory PathGraphSimulationResult.fromMap(Map<String, dynamic> map) {
    return PathGraphSimulationResult(
      (map['traversals'] as List<dynamic>).map(
        (result) => PathSimulatedTraversal.fromMap(
          Map<String, dynamic>.from(result as Map),
        ),
      ),
    );
  }

  List<PathSimulationResult> get traversals => List.unmodifiable(
    simulatedTraversals.map((traversal) => traversal.simulation),
  );

  late final Map<String, List<PreviewRouteTime>> routeTimesByLeafNodeId =
      _groupRouteTimes();

  Map<String, List<PreviewRouteTime>> _groupRouteTimes() {
    final runtimes = <String, List<PreviewRouteTime>>{};
    for (final (index, traversal) in simulatedTraversals.indexed) {
      runtimes.putIfAbsent(traversal.leafNodeId, () => []).add((
        routeIndex: index,
        seconds: traversal.simulation.totalTimeSeconds,
      ));
    }
    return Map.unmodifiable({
      for (final entry in runtimes.entries)
        entry.key: List<PreviewRouteTime>.unmodifiable(entry.value),
    });
  }

  Map<String, List<double>> get runtimesByLeafNodeId => Map.unmodifiable({
    for (final entry in routeTimesByLeafNodeId.entries)
      entry.key: List<double>.unmodifiable(
        entry.value.map((route) => route.seconds).toList()..sort(),
      ),
  });

  double get totalTimeSeconds => simulatedTraversals.fold(
    0.0,
    (longest, traversal) =>
        math.max(longest, traversal.simulation.totalTimeSeconds),
  );

  Map<String, dynamic> toMap() => {
    'traversals': simulatedTraversals
        .map((result) => result.toMap())
        .toList(growable: false),
  };
}

/// A non-throwing result envelope suitable for a Flutter isolate boundary.
class PathSimulationOutcome {
  final PathGraphSimulationResult? result;
  final PathSimulationFailure? failure;

  const PathSimulationOutcome._({this.result, this.failure});

  const PathSimulationOutcome.success(PathGraphSimulationResult result)
    : this._(result: result);

  const PathSimulationOutcome.failed(PathSimulationFailure failure)
    : this._(failure: failure);

  factory PathSimulationOutcome.fromMap(Map<String, dynamic> map) {
    final resultMap = map['result'];
    if (resultMap is Map) {
      return PathSimulationOutcome.success(
        PathGraphSimulationResult.fromMap(Map<String, dynamic>.from(resultMap)),
      );
    }
    final failureMap = Map<String, dynamic>.from(map['failure'] as Map);
    return PathSimulationOutcome.failed(
      PathSimulationFailure(
        PathSimulationFailureKind.values.byName(failureMap['kind'] as String),
        failureMap['message'] as String,
      ),
    );
  }

  bool get isSuccess => result != null;

  Map<String, dynamic> toMap() {
    final successfulResult = result;
    if (successfulResult != null) {
      return {'result': successfulResult.toMap()};
    }
    return {
      'failure': {'kind': failure!.kind.name, 'message': failure!.message},
    };
  }
}

/// Deterministic path graph simulation.
abstract final class PathSimulator {
  static const double periodSeconds = 0.02;
  static const int maximumStepsPerPath = 6000;
  static const int stalledStepLimit = 250;

  /// Enumerates every unique branch traversal from the single graph root to a
  /// leaf. Condition transitions use their configured preview distance.
  static List<PathSimulationPathSnapshot> previewTraversals(
    path_model.Path path,
  ) {
    path.synchronizeInheritedTargets();
    final roots = path.rootNodes;
    if (roots.length != 1) {
      return const [];
    }

    final nodesById = {for (final node in path.nodes) node.id: node};
    final outgoing = <String, List<path_model.PathBranch>>{};
    for (final branch in path.branches) {
      outgoing.putIfAbsent(branch.sourceId, () => []).add(branch);
    }
    final traversals = <PathSimulationPathSnapshot>[];
    // Each preview follows one branch, but approach speeds depend on all reachable leaves.
    final distancesToEnd = <String, double>{};
    double distanceToEnd(path_model.PathNode node) {
      final cached = distancesToEnd[node.id];
      if (cached != null) return cached;
      final edges = outgoing[node.id] ?? const [];
      var shortest = edges.isEmpty ? 0.0 : double.infinity;
      for (final edge in edges) {
        final next = nodesById[edge.targetId];
        if (next == null) continue;
        final length = node.waypoint.position.getDistance(
          next.waypoint.position,
        );
        shortest = math.min(shortest, length + distanceToEnd(next));
      }
      return distancesToEnd[node.id] = shortest;
    }

    void visit(
      path_model.PathNode node,
      List<path_model.PathNode> nodes,
      List<path_model.PathBranch> branches,
    ) {
      final allOutgoing = outgoing[node.id] ?? const [];
      if (allOutgoing.isEmpty) {
        traversals.add(
          _snapshotForTraversal(path, nodes, branches, distancesToEnd),
        );
        return;
      }
      for (final branch in allOutgoing) {
        final target = nodesById[branch.targetId];
        if (target == null) {
          continue;
        }
        visit(target, [...nodes, target], [...branches, branch]);
      }
    }

    final root = roots.single;
    distanceToEnd(root);
    visit(root, [root], const []);
    return List.unmodifiable(traversals);
  }

  /// Kept as a source-compatible alias for callers of the first graph-preview
  /// implementation. It now includes condition branches as well.
  static List<PathSimulationPathSnapshot> distanceTraversals(
    path_model.Path path,
  ) => previewTraversals(path);

  static Future<PathSimulationOutcome> simulatePathInBackground(
    path_model.Path path,
    RobotConfig robotConfig,
  ) async {
    try {
      final traversals = previewTraversals(path);
      if (traversals.isEmpty) {
        return const PathSimulationOutcome.failed(
          PathSimulationFailure(
            PathSimulationFailureKind.invalidPath,
            'No complete root-to-leaf traversal can be previewed.',
          ),
        );
      }
      final request = <String, dynamic>{
        'traversals': traversals
            .map((path) => path.toMap())
            .toList(growable: false),
        'config': PathRobotConfigSnapshot.fromRobotConfig(robotConfig).toMap(),
      };
      return PathSimulationOutcome.fromMap(
        await compute(_runPathSimulationRequest, request),
      );
    } on PathSimulationFailure catch (failure) {
      return PathSimulationOutcome.failed(failure);
    } catch (error) {
      return PathSimulationOutcome.failed(
        PathSimulationFailure(
          PathSimulationFailureKind.invalidConfiguration,
          error.toString(),
        ),
      );
    }
  }

  static PathSimulationOutcome simulateTraversals(
    List<PathSimulationPathSnapshot> traversals,
    PathRobotConfigSnapshot robotConfig,
  ) {
    if (traversals.isEmpty) {
      return const PathSimulationOutcome.failed(
        PathSimulationFailure(
          PathSimulationFailureKind.invalidPath,
          'At least one preview traversal is required for simulation.',
        ),
      );
    }

    final successfulResults = <PathSimulatedTraversal>[];
    PathSimulationFailure? firstFailure;
    for (final traversal in traversals) {
      try {
        successfulResults.add(
          PathSimulatedTraversal(
            path: traversal,
            simulation: simulateTraversal(
              traversal,
              robotConfig,
            ).single.simulation,
          ),
        );
      } on PathSimulationFailure catch (failure) {
        firstFailure ??= failure;
      } catch (error) {
        firstFailure ??= PathSimulationFailure(
          PathSimulationFailureKind.invalidConfiguration,
          error.toString(),
        );
      }
    }
    if (successfulResults.isNotEmpty) {
      return PathSimulationOutcome.success(
        PathGraphSimulationResult(successfulResults),
      );
    }
    return PathSimulationOutcome.failed(
      firstFailure ??
          const PathSimulationFailure(
            PathSimulationFailureKind.invalidPath,
            'No preview traversal could be simulated.',
          ),
    );
  }

  static PathSimulationPathSnapshot _snapshotForTraversal(
    path_model.Path path,
    List<path_model.PathNode> nodes,
    List<path_model.PathBranch> branches,
    Map<String, double> distancesToEnd,
  ) {
    final leaf = nodes.last;
    return PathSimulationPathSnapshot(
      name: path.name,
      nodeIds: [for (final node in nodes) node.id],
      branchIds: [for (final branch in branches) branch.id],
      branchEvents: [for (final branch in branches) branch.events],
      waypoints: [
        for (var index = 0; index < nodes.length; index++)
          PathSimulationWaypoint.fromWaypoint(
            nodes[index].waypoint,
            distanceToEnd: distancesToEnd[nodes[index].id]!,
            handoffDistance: index < branches.length
                ? _previewDistance(branches[index].transition)
                : 0,
          ),
      ],
      endToleranceMeters: leaf.endTolerance.distanceMeters.toDouble(),
      endAngleToleranceRadians:
          leaf.endTolerance.angleDegrees.toDouble() * math.pi / 180,
    );
  }

  static num _previewDistance(PathTransition transition) {
    return switch (transition) {
      DistanceTransition(:final distanceMeters) => distanceMeters,
      ConditionTransition(:final previewDistanceMeters) =>
        previewDistanceMeters,
    };
  }

  /// Simulates one physical traversal once for all requested auto handoffs.
  /// A null distance requests normal path completion. A distance handoff uses
  /// the first state within range while approaching the final waypoint, or the
  /// completed state if the follower finishes before reaching that distance.
  static Iterable<({double? handoffDistance, PathSimulationResult simulation})>
  simulateTraversal(
    PathSimulationPathSnapshot path,
    PathRobotConfigSnapshot robotConfig, {
    PathSimulationState? startingState,
    Set<double?> handoffDistances = const {null},
  }) sync* {
    _validatePath(path);
    final initialState = startingState ?? _standaloneInitialState(path);
    final remaining = handoffDistances.whereType<double>().toList()..sort();
    final needsCompletion = handoffDistances.contains(null);
    final follower = PathFollower(
      waypoints: path.waypoints,
      maxBrakingAcceleration: robotConfig.maxBrakingAcceleration,
      endToleranceMeters: path.endToleranceMeters,
      endAngleToleranceRadians: path.endAngleToleranceRadians,
      initialPose: initialState.pose,
      initialRobotRelativeSpeeds: initialState.robotRelativeSpeeds,
      targetFirstWaypoint: true,
    );
    final generator = SwerveSetpointGenerator(robotConfig);
    var setpoint = SwerveSetpoint.fromSimulationState(initialState);
    var currentState = initialState;
    var lastProgressState = initialState;
    var stalledSteps = 0;
    final eventMarkers = <PathBranchEventMarker>[];
    final triggered = <(int, int)>{};

    void evaluateEvents(int targetIndex, double time) {
      final branchIndex = targetIndex - 1;
      if (branchIndex < 0 || branchIndex >= path.branchIds.length) return;
      final source = path.waypoints[branchIndex].position;
      final target = path.waypoints[targetIndex].position;
      final distance = source.getDistance(target);
      if (distance == 0) return;
      final ratio =
          currentState.pose.translation.getDistance(target) / distance;
      final events = path.branchEvents[branchIndex];
      for (var index = 0; index < events.length; index++) {
        final event = events[index];
        if (!triggered.contains((branchIndex, index)) &&
            ratio <= 1 - event.position) {
          triggered.add((branchIndex, index));
          eventMarkers.add(
            PathBranchEventMarker(
              branchId: path.branchIds[branchIndex],
              eventIndex: index,
              name: event.name,
              timeSeconds: time,
              pose: currentState.pose,
            ),
          );
        }
      }
    }

    final samples = <PathSimulationSample>[
      PathSimulationSample(timeSeconds: 0, state: initialState),
    ];

    for (var step = 1; step <= maximumStepsPerPath; step++) {
      final previousTarget = follower.targetWaypointIndex;
      final evaluationTime = (step - 1) * periodSeconds;
      evaluateEvents(previousTarget, evaluationTime);
      final desiredSpeeds = follower.calculate(
        currentState.pose,
        currentState.robotRelativeSpeeds,
      );
      if (follower.targetWaypointIndex != previousTarget) {
        evaluateEvents(follower.targetWaypointIndex, evaluationTime);
      }
      if (remaining.isNotEmpty &&
          follower.targetWaypointIndex == path.waypoints.length - 1) {
        final distance = currentState.pose.translation.getDistance(
          path.waypoints.last.position,
        );
        if (distance <= remaining.last) {
          final result = PathSimulationResult(
            samples,
            branchEventMarkers: eventMarkers,
          );
          do {
            yield (handoffDistance: remaining.removeLast(), simulation: result);
          } while (remaining.isNotEmpty && distance <= remaining.last);
          if (remaining.isEmpty && !needsCompletion) return;
        }
      }
      setpoint = generator.generateSetpoint(setpoint, desiredSpeeds);
      currentState = PathSimulationState(
        pose: PathSimulationMath.integratePose(
          currentState.pose,
          setpoint.robotRelativeSpeeds,
          periodSeconds,
        ),
        robotRelativeSpeeds: setpoint.robotRelativeSpeeds,
        moduleStates: setpoint.moduleStates,
      );
      _validateState(currentState);
      samples.add(
        PathSimulationSample(
          timeSeconds: step * periodSeconds,
          state: currentState,
        ),
      );

      if (_madePhysicalProgress(lastProgressState, currentState)) {
        lastProgressState = currentState;
        stalledSteps = 0;
      } else {
        stalledSteps++;
      }

      if (follower.isFinished) {
        final result = PathSimulationResult(
          samples,
          branchEventMarkers: eventMarkers,
        );
        for (final threshold in remaining) {
          yield (handoffDistance: threshold, simulation: result);
        }
        if (needsCompletion) yield (handoffDistance: null, simulation: result);
        return;
      }
      if (stalledSteps >= stalledStepLimit) {
        throw PathSimulationFailure(
          PathSimulationFailureKind.stalled,
          'Simulation of "${path.name}" stopped making progress.',
        );
      }
    }

    throw PathSimulationFailure(
      PathSimulationFailureKind.timedOut,
      'Simulation of "${path.name}" exceeded 120 seconds.',
    );
  }

  static PathSimulationState _standaloneInitialState(
    PathSimulationPathSnapshot path,
  ) {
    final first = path.waypoints.first;
    return PathSimulationState.atRest(
      Pose2d(first.position, first.rotation ?? const Rotation2d()),
    );
  }

  static bool _madePhysicalProgress(
    PathSimulationState previous,
    PathSimulationState current,
  ) {
    if (previous.pose.translation.getDistance(current.pose.translation) >
            1e-5 ||
        (current.pose.rotation - previous.pose.rotation).radians.abs() > 1e-5 ||
        (current.robotRelativeSpeeds.vx - previous.robotRelativeSpeeds.vx)
                .abs() >
            1e-5 ||
        (current.robotRelativeSpeeds.vy - previous.robotRelativeSpeeds.vy)
                .abs() >
            1e-5 ||
        (current.robotRelativeSpeeds.omega - previous.robotRelativeSpeeds.omega)
                .abs() >
            1e-5) {
      return true;
    }
    for (var index = 0; index < current.moduleStates.length; index++) {
      final before = previous.moduleStates[index];
      final after = current.moduleStates[index];
      if ((after.speedMetersPerSecond - before.speedMetersPerSecond).abs() >
              1e-5 ||
          (after.angle - before.angle).radians.abs() > 1e-5) {
        return true;
      }
    }
    return false;
  }

  static void _validatePath(PathSimulationPathSnapshot path) {
    if (path.waypoints.isEmpty ||
        path.nodeIds.length != path.waypoints.length ||
        path.branchIds.length != path.waypoints.length - 1 ||
        path.branchEvents.length != path.branchIds.length) {
      throw PathSimulationFailure(
        PathSimulationFailureKind.invalidPath,
        'Path "${path.name}" has an invalid traversal.',
      );
    }
    if (!path.endToleranceMeters.isFinite ||
        path.endToleranceMeters < 0 ||
        !path.endAngleToleranceRadians.isFinite ||
        path.endAngleToleranceRadians < 0) {
      throw PathSimulationFailure(
        PathSimulationFailureKind.invalidPath,
        'Path "${path.name}" has invalid end tolerances.',
      );
    }
    for (final waypoint in path.waypoints) {
      if (!waypoint.position.x.toDouble().isFinite ||
          !waypoint.position.y.toDouble().isFinite ||
          !(waypoint.rotation?.radians.toDouble().isFinite ?? true) ||
          !(waypoint.pointTowardsTarget?.x.toDouble().isFinite ?? true) ||
          !(waypoint.pointTowardsTarget?.y.toDouble().isFinite ?? true) ||
          !waypoint.pointTowardsRotationOffset.radians.toDouble().isFinite ||
          !waypoint.maxVelocity.isFinite ||
          waypoint.maxVelocity < 0 ||
          !waypoint.handoffDistance.isFinite ||
          waypoint.handoffDistance < 0 ||
          !waypoint.maxAngularVelocityRadiansPerSecond.isFinite ||
          waypoint.maxAngularVelocityRadiansPerSecond < 0 ||
          !waypoint.maxAngularAccelerationRadiansPerSecondSquared.isFinite ||
          waypoint.maxAngularAccelerationRadiansPerSecondSquared < 0) {
        throw PathSimulationFailure(
          PathSimulationFailureKind.invalidPath,
          'Path "${path.name}" contains invalid waypoint values.',
        );
      }
    }
  }

  static void _validateState(PathSimulationState state) {
    if (!PathSimulationMath.isFinitePose(state.pose) ||
        !PathSimulationMath.isFiniteChassisSpeeds(state.robotRelativeSpeeds) ||
        state.moduleStates.any(
          (module) =>
              !module.speedMetersPerSecond.isFinite ||
              !module.angle.radians.toDouble().isFinite,
        )) {
      throw const PathSimulationFailure(
        PathSimulationFailureKind.nonFiniteState,
        'The simulated robot state became non-finite.',
      );
    }
  }
}

Map<String, dynamic> _runPathSimulationRequest(Map<String, dynamic> request) {
  try {
    final traversals = (request['traversals'] as List<dynamic>)
        .map(
          (path) => PathSimulationPathSnapshot.fromMap(
            Map<String, dynamic>.from(path as Map),
          ),
        )
        .toList(growable: false);
    final config = PathRobotConfigSnapshot.fromMap(
      Map<String, dynamic>.from(request['config'] as Map),
    );
    return PathSimulator.simulateTraversals(traversals, config).toMap();
  } on PathSimulationFailure catch (failure) {
    return PathSimulationOutcome.failed(failure).toMap();
  } catch (error) {
    return PathSimulationOutcome.failed(
      PathSimulationFailure(
        PathSimulationFailureKind.invalidConfiguration,
        error.toString(),
      ),
    ).toMap();
  }
}
