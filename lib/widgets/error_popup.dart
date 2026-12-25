import 'package:material_ui/material_ui.dart';
import 'package:flutter/services.dart';
import 'package:pathplanner/theme.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:shared_preferences/shared_preferences.dart';
import 'package:url_launcher/url_launcher.dart';

class ErrorPopup extends StatelessWidget {
  final SharedPreferences prefs;
  final Object error;
  final StackTrace stackTrace;

  late final Color _teamColor;

  static const String _reportURL =
      'https://github.com/mjansen4857/pathplanner/issues/new?assignees=&labels=bug&projects=&template=bug_report.md&title=';

  ErrorPopup({
    super.key,
    required this.prefs,
    required this.error,
    required this.stackTrace,
  }) {
    _teamColor = Color(prefs.getInt(PrefsKeys.teamColor) ?? Defaults.teamColor);
  }

  @override
  Widget build(BuildContext context) {
    final theme = pathPlannerTheme(_teamColor);
    final colors = theme.colorScheme;
    return MaterialApp(
      title: 'Error',
      theme: theme,
      home: Scaffold(
        backgroundColor: colors.surfaceContainer,
        body: Padding(
          padding: const EdgeInsets.all(20),
          child: Column(
            crossAxisAlignment: CrossAxisAlignment.stretch,
            children: [
              Row(
                mainAxisAlignment: MainAxisAlignment.center,
                children: [
                  Icon(Icons.error_outline_rounded, color: colors.error),
                  const SizedBox(width: 8),
                  Flexible(
                    child: Text(
                      'Uncaught Error',
                      style: theme.dialogTheme.titleTextStyle,
                    ),
                  ),
                ],
              ),
              const SizedBox(height: 16),
              Expanded(
                child: DecoratedBox(
                  decoration: BoxDecoration(
                    color: colors.surface,
                    borderRadius: BorderRadius.circular(9),
                    border: Border.all(color: colors.outlineVariant),
                  ),
                  child: Center(
                    child: SingleChildScrollView(
                      padding: const EdgeInsets.all(12),
                      child: Text(
                        '$error',
                        textAlign: TextAlign.center,
                        style: theme.textTheme.bodyMedium,
                      ),
                    ),
                  ),
                ),
              ),
              const SizedBox(height: 12),
              FilledButton.icon(
                icon: const Icon(Icons.copy, size: 18),
                label: const Text('Copy Stack Trace'),
                onPressed: () => Clipboard.setData(
                  ClipboardData(text: stackTrace.toString()),
                ),
              ),
              const SizedBox(height: 4),
              OutlinedButton.icon(
                icon: const Icon(Icons.open_in_new_rounded, size: 18),
                label: const Text('Report Issue'),
                onPressed: () async {
                  final url = Uri.parse(_reportURL);
                  if (await canLaunchUrl(url)) {
                    launchUrl(url);
                  }
                },
              ),
            ],
          ),
        ),
      ),
    );
  }
}
