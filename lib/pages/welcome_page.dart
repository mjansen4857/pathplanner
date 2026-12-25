import 'dart:io';
import 'dart:math' as math;
import 'dart:ui';

import 'package:file_selector/file_selector.dart';
import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/widgets/custom_appbar.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:pathplanner/widgets/welcome_trajectory.dart';

class WelcomePage extends StatefulWidget {
  final String appVersion;

  const WelcomePage({required this.appVersion, super.key});

  @override
  State<WelcomePage> createState() => _WelcomePageState();
}

class _WelcomePageState extends State<WelcomePage>
    with SingleTickerProviderStateMixin {
  late final _entrance = AnimationController(
    vsync: this,
    duration: const Duration(milliseconds: 3600),
  );

  @override
  void didChangeDependencies() {
    super.didChangeDependencies();
    if (MediaQuery.disableAnimationsOf(context)) {
      _entrance.value = 1;
    } else if (_entrance.isDismissed) {
      _entrance.forward();
    }
  }

  @override
  void dispose() {
    _entrance.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    final colors = Theme.of(context).colorScheme;
    return Scaffold(
      appBar: CustomAppBar(
        titleWidget: const Text(
          'PathPlanner',
          style: TextStyle(fontSize: 20, fontWeight: FontWeight.w500),
        ),
        automaticallyImplyLeading: false,
      ),
      body: LayoutBuilder(
        builder: (context, constraints) {
          final compact = constraints.maxHeight < 440;
          final narrow = constraints.maxWidth < 860;
          final logoSize = (constraints.maxHeight * 0.25).clamp(88.0, 176.0);

          return Stack(
            fit: StackFit.expand,
            children: [
              ExcludeSemantics(
                child: RepaintBoundary(
                  child: DecoratedBox(
                    position: DecorationPosition.foreground,
                    decoration: BoxDecoration(
                      gradient: RadialGradient(
                        radius: 1.1,
                        colors: [
                          colors.surfaceContainerLowest,
                          colors.surfaceContainerLowest.withAlpha(205),
                          colors.surfaceContainerLowest,
                        ],
                      ),
                    ),
                    child: Center(
                      child: ImageFiltered(
                        imageFilter: ImageFilter.blur(sigmaX: 12, sigmaY: 12),
                        child: FieldImage.defaultField.getWidget(),
                      ),
                    ),
                  ),
                ),
              ),
              WelcomeTrajectory(progress: _entrance),
              Center(
                child: SingleChildScrollView(
                  padding: const EdgeInsets.symmetric(vertical: 12),
                  child: Column(
                    mainAxisSize: MainAxisSize.min,
                    children: [
                      _animatedLogo(logoSize),
                      SizedBox(height: compact ? 2 : 8),
                      _reveal(
                        0.02,
                        Text(
                          'PathPlanner',
                          style: TextStyle(
                            fontSize: compact
                                ? 36
                                : narrow
                                ? 40
                                : 52,
                            height: 1.15,
                            fontWeight: FontWeight.w700,
                            letterSpacing: compact ? -1.1 : -1.8,
                            color: colors.onSurface,
                          ),
                        ),
                      ),
                      SizedBox(height: compact ? 4 : 8),
                      _reveal(
                        0.05,
                        Text(
                          'v${widget.appVersion}',
                          style: TextStyle(
                            fontSize: 15,
                            letterSpacing: 0.4,
                            color: colors.onSurfaceVariant,
                            fontFeatures: const [FontFeature.tabularFigures()],
                          ),
                        ),
                      ),
                      SizedBox(height: compact ? 18 : 36),
                      ElevatedButton.icon(
                        style: ElevatedButton.styleFrom(
                          backgroundColor: colors.primary,
                          foregroundColor: colors.onPrimary,
                          elevation: 0,
                          minimumSize: Size(236, compact ? 44 : 52),
                        ),
                        onPressed: _showOpenProjectDialog,
                        icon: const Icon(Icons.folder_open_rounded, size: 21),
                        label: const Text(
                          'Open Robot Project',
                          style: TextStyle(
                            fontSize: 16,
                            fontWeight: FontWeight.w600,
                          ),
                        ),
                      ),
                    ],
                  ),
                ),
              ),
            ],
          );
        },
      ),
    );
  }

  Widget _animatedLogo(double size) {
    return AnimatedBuilder(
      animation: _entrance,
      child: Image.asset(
        'images/icon.png',
        width: size,
        height: size,
        excludeFromSemantics: true,
      ),
      builder: (context, child) {
        final appear = const Interval(
          0,
          0.24,
          curve: Curves.easeOutBack,
        ).transform(_entrance.value);
        // Reflect the passing robot on the logo as it crosses the center.
        final crossing = const Interval(0.39, 0.56).transform(_entrance.value);
        final lift = math.sin(crossing * math.pi);
        final x = crossing * 4 - 2;
        return Transform.scale(
          scale: 0.62 + appear * 0.38 + lift * 0.08,
          child: Transform.rotate(
            angle: (appear - 1) * 0.32,
            child: crossing > 0 && crossing < 1
                ? ShaderMask(
                    blendMode: BlendMode.srcATop,
                    shaderCallback: (bounds) => LinearGradient(
                      begin: Alignment(x - 0.55, -0.19),
                      end: Alignment(x + 0.55, 0.19),
                      colors: const [
                        Colors.transparent,
                        Colors.white38,
                        Colors.transparent,
                      ],
                    ).createShader(bounds),
                    child: child,
                  )
                : child,
          ),
        );
      },
    );
  }

  Widget _reveal(double start, Widget child) {
    final animation = _entrance.drive(
      CurveTween(
        curve: Interval(start, start + 0.16, curve: Curves.easeOutCubic),
      ),
    );
    return FadeTransition(
      opacity: animation,
      child: SlideTransition(
        position: Tween(
          begin: const Offset(0, 0.25),
          end: Offset.zero,
        ).animate(animation),
        child: child,
      ),
    );
  }

  Future<void> _showOpenProjectDialog() async {
    final projectFolder = await getDirectoryPath(
      confirmButtonText: 'Open Project',
      initialDirectory: Directory.current.path,
    );

    if (mounted && projectFolder != null) {
      Navigator.pop(context, projectFolder);
    }
  }
}
