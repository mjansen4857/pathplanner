import 'package:material_ui/material_ui.dart';
import 'package:window_manager/window_manager.dart';

/// Caption controls for the platforms where PathPlanner draws its title bar.
class WindowButton extends StatelessWidget {
  final VoidCallback onPressed;
  final String tooltip;
  final IconData icon;
  final double iconSize;
  final bool destructive;

  const WindowButton({
    required this.onPressed,
    required this.tooltip,
    required this.icon,
    this.iconSize = 18,
    this.destructive = false,
    super.key,
  });

  @override
  Widget build(BuildContext context) {
    final colors = Theme.of(context).colorScheme;
    return SizedBox(
      width: 45,
      height: kToolbarHeight,
      child: IconButton(
        tooltip: tooltip,
        onPressed: onPressed,
        icon: Icon(icon, size: iconSize),
        style: ButtonStyle(
          shape: const WidgetStatePropertyAll(LinearBorder()),
          overlayColor: const WidgetStatePropertyAll(Colors.transparent),
          backgroundColor: WidgetStateProperty.resolveWith((states) {
            if (states.contains(WidgetState.pressed)) {
              return destructive ? colors.errorContainer : colors.surfaceBright;
            }
            if (states.contains(WidgetState.hovered) ||
                states.contains(WidgetState.focused)) {
              return destructive
                  ? colors.error
                  : colors.surfaceContainerHighest;
            }
            return Colors.transparent;
          }),
          foregroundColor: WidgetStateProperty.resolveWith((states) {
            if (states.contains(WidgetState.pressed)) {
              return destructive ? colors.onErrorContainer : colors.onSurface;
            }
            if (states.contains(WidgetState.hovered) ||
                states.contains(WidgetState.focused)) {
              return destructive ? colors.onError : colors.onSurface;
            }
            return colors.onSurfaceVariant;
          }),
        ),
      ),
    );
  }
}

class MinimizeWindowButton extends WindowButton {
  MinimizeWindowButton({super.key})
    : super(
        tooltip: 'Minimize',
        icon: Icons.remove,
        onPressed: windowManager.minimize,
      );
}

class MaximizeWindowButton extends WindowButton {
  MaximizeWindowButton({super.key})
    : super(
        tooltip: 'Maximize or restore',
        icon: Icons.crop_square_rounded,
        iconSize: 17,
        onPressed: () async {
          if (await windowManager.isMaximized()) {
            windowManager.unmaximize();
          } else {
            windowManager.maximize();
          }
        },
      );
}

class CloseWindowButton extends WindowButton {
  CloseWindowButton({super.key})
    : super(
        tooltip: 'Close',
        icon: Icons.close_rounded,
        destructive: true,
        onPressed: windowManager.close,
      );
}
