import 'dart:convert';

import 'package:file/file.dart';
import 'package:github/github.dart';
import 'package:path/path.dart';
import 'package:pathplanner/services/log.dart';
import 'package:version/version.dart';
import 'package:http/http.dart' as http;

class UpdateChecker {
  final GitHub _github;
  static const _libraries = [
    'PathPlannerLibCore',
    'PathPlannerLibCommandsV2',
    'PathPlannerLibCommandsV3',
  ];

  UpdateChecker() : _github = GitHub();

  Future<bool> isGuiUpdateAvailable(String currentVersion) async {
    try {
      Release latestRelease = await _github.repositories.getLatestRelease(
        RepositorySlug('mjansen4857', 'pathplanner'),
      );
      String latestVersion = latestRelease.tagName!.substring(1);

      Log.verbose(
        'Current App Version: $currentVersion, Latest Release: $latestVersion',
      );

      Version current = Version.parse(currentVersion);
      Version latest = Version.parse(latestVersion);

      if (current.major == 0 && current.minor == 0 && current.patch == 0) {
        // Dev build
        return false;
      }

      return latest > current;
    } catch (_) {
      return false;
    }
  }

  Future<bool> isPPLibUpdateAvailable({
    required Directory projectDir,
    required FileSystem fs,
  }) async {
    for (final library in _libraries) {
      final file = fs.file(
        join(projectDir.path, 'vendordeps', '$library.json'),
      );
      if (!await file.exists()) continue;
      try {
        final local = jsonDecode(await file.readAsString());
        final uri = Uri.https(
          '3015rangerrobotics.github.io',
          '/pathplannerlib/$library.json',
        );
        final remote = jsonDecode(await http.read(uri));
        if (Version.parse(remote['version']) >
            Version.parse(local['version'])) {
          return true;
        }
      } catch (error) {
        Log.debug('Could not check $library for updates: $error');
      }
    }
    return false;
  }
}
