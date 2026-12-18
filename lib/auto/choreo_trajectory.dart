import 'dart:convert';

import 'package:file/file.dart';
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/services/log.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';

/// Reads recordings next to deploy/pathplanner, keyed by the full filename.
/// Only open files found in the directory, never a path taken from an auto.
Future<Map<String, PathSimulationResult>> loadChoreoTrajectories(
  Directory autosDirectory, {
  Set<String>? filenames,
}) async {
  if (filenames != null && filenames.isEmpty) return const {};
  final directory = autosDirectory.parent.parent.childDirectory('choreo');
  final trajectories = <String, PathSimulationResult>{};
  try {
    if (!directory.existsSync()) return trajectories;
    for (final file
        in directory.listSync(followLinks: false).whereType<File>()) {
      final name = file.basename;
      if (!name.endsWith('.traj') ||
          (filenames != null && !filenames.contains(name))) {
        continue;
      }
      try {
        trajectories[name] = _parseTrajectory(await file.readAsString());
      } catch (error, stack) {
        Log.warning('Failed to load Choreo preview: $name', error, stack);
      }
    }
  } on FileSystemException catch (error, stack) {
    Log.warning('Failed to list Choreo trajectories', error, stack);
  }
  return trajectories;
}

PathSimulationResult _parseTrajectory(String source) {
  final json = jsonDecode(source);
  if (json is! Map<String, dynamic>) {
    throw const FormatException('Expected a Choreo trajectory');
  }
  // Older Choreo exports stored samples at the top level and used timestamp.
  final trajectory = json['trajectory'] ?? json;
  if (trajectory is! Map || trajectory['samples'] is! List) {
    throw const FormatException('Missing Choreo samples');
  }
  final samples = <PathSimulationSample>[];
  for (final sample in trajectory['samples'] as List) {
    if (sample is! Map) throw const FormatException('Invalid Choreo sample');
    final t = sample['t'] ?? sample['timestamp'];
    final x = sample['x'];
    final y = sample['y'];
    final heading = sample['heading'];
    if (t is! num ||
        x is! num ||
        !x.isFinite ||
        y is! num ||
        !y.isFinite ||
        heading is! num ||
        !heading.isFinite) {
      throw const FormatException('Invalid Choreo time or pose');
    }
    final state = PathSimulationState.atRest(
      Pose2d(Translation2d(x, y), Rotation2d.fromRadians(heading)),
    );
    // Hold the first pose until its timestamp if the recording starts late.
    if (samples.isEmpty && t > 0) {
      samples.add(
        PathSimulationSample(timeSeconds: 0, state: state, isChoreo: true),
      );
    }
    samples.add(
      PathSimulationSample(
        timeSeconds: t.toDouble(),
        state: state,
        isChoreo: true,
      ),
    );
  }
  // Also checks for empty recordings and non-increasing or invalid times.
  return PathSimulationResult(samples);
}
