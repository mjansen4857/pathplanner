import 'package:flutter/foundation.dart';
import 'package:pathplanner/auto/pathplanner_auto.dart';
import 'package:pathplanner/config/robot_config.dart';
import 'package:pathplanner/path/graph.dart';
import 'package:pathplanner/path/path.dart' as path_model;
import 'package:pathplanner/path/simulation/path_simulator.dart';
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/path/simulation/swerve_module_state.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/util/wpimath/kinematics.dart';

typedef _Edge = ({String target, double? handoffDistance});
typedef _Step = ({
  List<PathSimulationPathSnapshot>? traversals,
  PathSimulationResult? trajectory,
  double delaySeconds,
  List<_Edge> outgoing,
});

/// Builds a preview of each selected route starting from the auto's saved pose.
abstract final class AutoSimulator {
  static Future<List<PathSimulationResult>> simulateAutoInBackground(
    PathPlannerAuto auto,
    List<path_model.Path> allPaths,
    Set<String> selectedNodeIds,
    RobotConfig config, {
    Map<String, PathSimulationResult> choreoTrajectories = const {},
  }) async {
    final roots = auto.rootNodes.where(
      (node) => selectedNodeIds.contains(node.id),
    );
    if (roots.length != 1) return [];
    final outgoing = <String, List<_Edge>>{};
    for (final branch in auto.branches) {
      if (!selectedNodeIds.contains(branch.sourceId) ||
          !selectedNodeIds.contains(branch.targetId)) {
        continue;
      }
      final transition = branch.transition;
      outgoing.putIfAbsent(branch.sourceId, () => []).add((
        target: branch.targetId,
        handoffDistance: transition is ConditionTransition
            ? transition.previewDistanceMeters.toDouble()
            : null,
      ));
    }
    final paths = {for (final path in allPaths) path.name: path};
    final traversalsByName = <String, List<PathSimulationPathSnapshot>>{};
    final steps = <String, _Step>{};
    for (final node in auto.nodes.where(
      (node) => selectedNodeIds.contains(node.id),
    )) {
      final children = outgoing[node.id] ?? const <_Edge>[];
      switch (node) {
        case PathAutoNode():
          final path = paths[node.pathName];
          steps[node.id] = (
            traversals: path == null
                ? []
                : traversalsByName.putIfAbsent(
                    path.name,
                    () => PathSimulator.previewTraversals(path),
                  ),
            trajectory: null,
            delaySeconds: 0,
            outgoing: children,
          );
        case ExternalCommandAutoNode():
          steps[node.id] = (
            traversals: null,
            trajectory: choreoTrajectories[node.choreoTrajectory],
            delaySeconds: node.previewDelaySeconds,
            outgoing: children,
          );
      }
    }
    // A single recording is already the entire route. Avoid copying all its
    // samples to an isolate and back just to return them unchanged.
    if (steps.length == 1) {
      final trajectory = steps.values.single.trajectory;
      if (trajectory != null) return [trajectory];
    }
    return compute(_simulateRoutes, (
      root: roots.single.id,
      steps: steps,
      startingPose: auto.startingPose,
      config: traversalsByName.isEmpty
          ? null
          : PathRobotConfigSnapshot.fromRobotConfig(config),
    ));
  }
}

List<PathSimulationResult> _simulateRoutes(
  ({
    String root,
    Map<String, _Step> steps,
    Pose2d startingPose,
    PathRobotConfigSnapshot? config,
  })
  request,
) {
  final routes = <PathSimulationResult>[];
  final segments = <PathSimulationResult>[];

  void visit(String id, PathSimulationState initialState) {
    final step = request.steps[id]!;

    void follow(PathSimulationResult segment, List<_Edge> outgoing) {
      segments.add(segment);
      if (outgoing.isEmpty) {
        final route = _joinSegments(segments);
        if (route != null) routes.add(route);
      } else {
        for (final edge in outgoing) {
          visit(edge.target, segment.terminalState);
        }
      }
      segments.removeLast();
    }

    final traversals = step.traversals;
    if (traversals == null) {
      follow(
        step.trajectory ?? _wait(initialState, step.delaySeconds),
        step.outgoing,
      );
      return;
    }
    final handoffs = step.outgoing.isEmpty
        ? <double?>{null}
        : {for (final edge in step.outgoing) edge.handoffDistance};
    for (final traversal in traversals) {
      final exits = <double?, PathSimulationResult>{};
      try {
        for (final exit in PathSimulator.simulateTraversal(
          traversal,
          request.config!,
          startingState: initialState,
          handoffDistances: handoffs,
        )) {
          exits[exit.handoffDistance] = exit.simulation;
        }
      } on PathSimulationFailure {
        // A stalled path may already have reached a conditional handoff.
      }
      if (step.outgoing.isEmpty) {
        final complete = exits[null];
        if (complete != null) follow(complete, const []);
      } else {
        for (final edge in step.outgoing) {
          final segment = exits[edge.handoffDistance];
          if (segment != null) follow(segment, [edge]);
        }
      }
    }
  }

  visit(request.root, PathSimulationState.atRest(request.startingPose));
  return routes;
}

PathSimulationResult _wait(PathSimulationState initial, double seconds) {
  if (seconds == 0) {
    return PathSimulationResult([
      PathSimulationSample(timeSeconds: 0, state: initial),
    ]);
  }
  final stopped = PathSimulationState(
    pose: initial.pose,
    robotRelativeSpeeds: const ChassisSpeeds(),
    moduleStates: [
      for (final module in initial.moduleStates)
        PathSimulationModuleState(angle: module.angle),
    ],
  );
  return PathSimulationResult([
    PathSimulationSample(timeSeconds: 0, state: stopped),
    PathSimulationSample(timeSeconds: seconds, state: stopped),
  ]);
}

PathSimulationResult? _joinSegments(List<PathSimulationResult> segments) {
  if (segments.length == 1) return segments.single;
  final samples = <PathSimulationSample>[];
  final markers = <PathBranchEventMarker>[];
  var elapsed = 0.0;
  for (final segment in segments) {
    final end = elapsed + segment.totalTimeSeconds;
    if (!end.isFinite) return null;
    for (final sample in segment.samples) {
      final time = elapsed + sample.timeSeconds;
      var stateBeforeJump = sample.stateBeforeJump;
      // The latest state owns a shared instant, including a command stop or
      // a delay smaller than the precision of the accumulated route time.
      if (samples.isNotEmpty && samples.last.timeSeconds == time) {
        final previous = samples.removeLast();
        final incoming = previous.stateBeforeJump ?? previous.state;
        // A recording can start anywhere. Finish the preceding segment at
        // its own pose without interpolating across the jump.
        if (samples.isNotEmpty &&
            (incoming.pose.translation != sample.pose.translation ||
                incoming.pose.rotation != sample.pose.rotation)) {
          stateBeforeJump = incoming;
        }
      }
      samples.add(
        PathSimulationSample(
          timeSeconds: time,
          state: sample.state,
          stateBeforeJump: stateBeforeJump,
          isChoreo: sample.isChoreo,
        ),
      );
    }
    for (final marker in segment.branchEventMarkers) {
      markers.add(
        PathBranchEventMarker(
          branchId: marker.branchId,
          eventIndex: marker.eventIndex,
          name: marker.name,
          timeSeconds: elapsed + marker.timeSeconds,
          pose: marker.pose,
        ),
      );
    }
    elapsed = end;
  }
  return PathSimulationResult(samples, branchEventMarkers: markers);
}
