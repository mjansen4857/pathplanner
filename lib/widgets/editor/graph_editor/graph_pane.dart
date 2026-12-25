import 'package:material_ui/material_ui.dart';
import 'package:multi_split_view/multi_split_view.dart';

/// The graph side of both split editors, including their inspector fields.
class GraphPane extends StatelessWidget {
  final Widget child;

  const GraphPane({super.key, required this.child});

  static MultiSplitViewThemeData splitTheme(ColorScheme colors) {
    return MultiSplitViewThemeData(
      dividerPainter: DividerPainters.grooved1(
        color: colors.outline,
        highlightedColor: colors.primary,
      ),
    );
  }

  @override
  Widget build(BuildContext context) {
    final theme = Theme.of(context);
    final colors = theme.colorScheme;
    return Theme(
      data: theme.copyWith(disabledColor: colors.onSurface.withAlpha(155)),
      child: Material(color: colors.surfaceContainerLow, child: child),
    );
  }
}

/// Keeps the two editors' primary actions, diagnostics and utility buttons aligned.
class GraphToolbar extends StatelessWidget {
  final List<Widget> Function(double availableWidth) actions;
  final Widget? diagnostics;
  final Widget? exportButton;
  final VoidCallback? onSideSwapped;

  const GraphToolbar({
    super.key,
    required this.actions,
    this.diagnostics,
    required this.exportButton,
    required this.onSideSwapped,
  });

  @override
  Widget build(BuildContext context) {
    return Padding(
      padding: const EdgeInsets.fromLTRB(12, 8, 8, 8),
      child: Row(
        children: [
          Expanded(
            child: LayoutBuilder(
              builder: (context, constraints) => Wrap(
                crossAxisAlignment: WrapCrossAlignment.center,
                spacing: 8,
                runSpacing: 4,
                children: [...actions(constraints.maxWidth), ?diagnostics],
              ),
            ),
          ),
          ?exportButton,
          IconButton(
            tooltip: 'Move to Other Side',
            onPressed: onSideSwapped,
            icon: const Icon(Icons.swap_horiz),
          ),
        ],
      ),
    );
  }
}
