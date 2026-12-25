import 'package:file/memory.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/auto/choreo_trajectory.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';

void main() {
  const recording = '''
    {
      "name": "Internal name",
      "trajectory": {
        "sampleType": "Swerve",
        "splits": [0, 2],
        "samples": [
          {"t": 0, "x": -3.5, "y": 2, "heading": -1},
          {"t": 0.137, "x": -1, "y": 3.25, "heading": 0, "vx": 4},
          {"t": 2, "x": 2, "y": 1, "heading": 1.57}
        ]
      }
    }
  ''';

  for (final deploy in ['/robot/src/main/deploy', '/python/deploy']) {
    test(
      'reads only .traj files in $deploy/choreo, using the file name',
      () async {
        final fs = MemoryFileSystem();
        final autos = fs.directory('$deploy/pathplanner/autos');
        final choreo = fs.directory('$deploy/choreo');
        expect(await loadChoreoTrajectories(autos), isEmpty);
        expect(choreo.existsSync(), isFalse);
        for (final file in [
          'choreo/Run.1.traj',
          'choreo/project.chor',
          'choreo/subdir/Nested.traj',
          'pathplanner/choreo/Wrong.traj',
          'Other.traj',
        ]) {
          fs.file('$deploy/$file')
            ..createSync(recursive: true)
            ..writeAsStringSync(recording);
        }
        final trajectories = await loadChoreoTrajectories(autos);
        expect(trajectories.keys, ['Run.1.traj']);
        final result = trajectories.values.single;
        expect(result.samples.every((sample) => sample.isChoreo), isTrue);
        expect(result.samples.map((s) => s.timeSeconds), [0, 0.137, 2]);
        expect(
          result.samples.first.pose.translation,
          const Translation2d(-3.5, 2),
        );
        expect(
          result.sampleAt(0.137).pose.translation,
          const Translation2d(-1, 3.25),
        );
        expect(result.terminalState.pose.rotation.radians, 1.57);
        expect(
          await loadChoreoTrajectories(autos, filenames: {'../Other.traj'}),
          isEmpty,
        );
      },
    );
  }

  test(
    'unreadable samples are skipped without losing other recordings',
    () async {
      final fs = MemoryFileSystem();
      final autos = fs.directory('/deploy/pathplanner/autos');
      final choreo = fs.directory('/deploy/choreo')
        ..createSync(recursive: true);
      const first = '{"t":0, "x":1, "y":2, "heading":3}';
      for (final (index, source) in [
        '{',
        '{"trajectory":{}}',
        '{"samples":[]}',
        '{"samples":[{"x":1,"y":0,"t":0}]}',
        '{"samples":[{"x":1,"y":1e999,"t":0,"heading":0}]}',
        '{"samples":[{"x":1,"y":0,"t":-1,"heading":0}]}',
        '{"samples":[$first,$first]}',
      ].indexed) {
        choreo.childFile('bad$index.traj').writeAsStringSync(source);
      }
      choreo.childFile('modern.traj').writeAsStringSync(recording);
      choreo
          .childFile('legacy.traj')
          .writeAsStringSync(
            '{"samples":[{"x":2,"y":1,"heading":0.3,"timestamp":0.25}]}',
          );
      final valid = await loadChoreoTrajectories(autos);
      expect(valid.keys, unorderedEquals(['modern.traj', 'legacy.traj']));
      expect(valid['legacy.traj']!.totalTimeSeconds, 0.25);
      expect(
        valid['legacy.traj']!.sampleAt(0).pose.translation,
        const Translation2d(2, 1),
      );
      final selected = await loadChoreoTrajectories(
        autos,
        filenames: {'modern.traj'},
      );
      expect(selected.keys, ['modern.traj']);
    },
  );
}
