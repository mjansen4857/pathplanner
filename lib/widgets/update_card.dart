import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/services/update_checker.dart';
import 'package:url_launcher/url_launcher.dart';

class UpdateCard extends StatefulWidget {
  final String currentVersion;
  final UpdateChecker updateChecker;

  const UpdateCard({
    required this.currentVersion,
    required this.updateChecker,
    super.key,
  });

  @override
  State<UpdateCard> createState() => _UpdateCardState();
}

class _UpdateCardState extends State<UpdateCard> with TickerProviderStateMixin {
  late AnimationController _updateController;
  late Animation<Offset> _offsetAnimation;
  bool _visible = false;
  final String _releaseURL =
      'https://github.com/mjansen4857/pathplanner/releases/latest';

  @override
  void initState() {
    super.initState();
    _updateController = AnimationController(
      vsync: this,
      duration: const Duration(milliseconds: 400),
    );
    _offsetAnimation = Tween<Offset>(
      begin: const Offset(0, -0.05),
      end: Offset.zero,
    ).animate(CurvedAnimation(parent: _updateController, curve: Curves.ease));

    widget.updateChecker.isGuiUpdateAvailable(widget.currentVersion).then((
      value,
    ) {
      if (value && mounted) {
        setState(() {
          _visible = value;
          _updateController.forward();
        });
      }
    });
  }

  @override
  void dispose() {
    _updateController.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return Visibility(
      visible: _visible,
      child: SlideTransition(
        position: _offsetAnimation,
        child: UpdateNotice(
          message: 'PathPlanner update available!',
          onDismiss: () => setState(() => _visible = false),
          onUpdate: () async {
            final url = Uri.parse(_releaseURL);
            if (await canLaunchUrl(url)) {
              launchUrl(url);
            }
          },
        ),
      ),
    );
  }
}

/// Shared presentation for the app and library update notices.
class UpdateNotice extends StatelessWidget {
  final String message;
  final VoidCallback onDismiss;
  final VoidCallback? onUpdate;

  const UpdateNotice({
    required this.message,
    required this.onDismiss,
    this.onUpdate,
    super.key,
  });

  @override
  Widget build(BuildContext context) {
    final colors = Theme.of(context).colorScheme;
    return SizedBox(
      width: 488,
      child: Card(
        elevation: 4,
        color: colors.surfaceContainerHigh,
        surfaceTintColor: Colors.transparent,
        shape: RoundedRectangleBorder(
          borderRadius: BorderRadius.circular(12),
          side: BorderSide(color: colors.outlineVariant),
        ),
        child: Padding(
          padding: const EdgeInsets.fromLTRB(16, 8, 8, 8),
          child: Row(
            children: [
              Icon(
                Icons.system_update_alt_rounded,
                size: 20,
                color: colors.primary,
              ),
              const SizedBox(width: 12),
              Expanded(
                child: Text(
                  message,
                  style: const TextStyle(
                    fontSize: 14,
                    fontWeight: FontWeight.w500,
                  ),
                ),
              ),
              if (onUpdate != null)
                FilledButton(onPressed: onUpdate, child: const Text('Update')),
              const SizedBox(width: 6),
              TextButton(
                onPressed: onDismiss,
                style: TextButton.styleFrom(
                  foregroundColor: colors.onSurfaceVariant,
                ),
                child: const Text('Dismiss'),
              ),
            ],
          ),
        ),
      ),
    );
  }
}
