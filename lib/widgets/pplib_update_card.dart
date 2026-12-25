import 'package:file/file.dart';
import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/services/update_checker.dart';
import 'package:pathplanner/widgets/update_card.dart';

class PPLibUpdateCard extends StatefulWidget {
  final Directory projectDir;
  final FileSystem fs;
  final UpdateChecker updateChecker;

  const PPLibUpdateCard({
    required this.projectDir,
    required this.fs,
    required this.updateChecker,
    super.key,
  });

  @override
  State<PPLibUpdateCard> createState() => _PPLibUpdateCardState();
}

class _PPLibUpdateCardState extends State<PPLibUpdateCard>
    with SingleTickerProviderStateMixin {
  late AnimationController _updateController;
  late Animation<Offset> _offsetAnimation;
  bool _visible = false;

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

    widget.updateChecker
        .isPPLibUpdateAvailable(projectDir: widget.projectDir, fs: widget.fs)
        .then((value) {
          if (value && mounted) {
            setState(() {
              _visible = true;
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
          message: 'PathPlannerLib update available!',
          onDismiss: () => setState(() => _visible = false),
        ),
      ),
    );
  }
}
