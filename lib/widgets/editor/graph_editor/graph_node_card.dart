import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/widgets/editor/graph_editor/graph_node_badges.dart';
import 'package:pathplanner/widgets/editor/graph_editor/visual_graph_editor.dart';

/// Shared frame for waypoint, path and command nodes. The body is sized by
/// each editor, but ports and drag handles always line up with the graph.
class GraphNodeCard extends StatefulWidget {
  final String nodeId;
  final String title;
  final Widget leading;
  final int incoming;
  final int outgoing;
  final bool selected;
  final Key deleteKey;
  final String deleteTooltip;
  final VoidCallback? onDelete;
  final Widget? runtimeFlag;
  final List<Widget> children;

  const GraphNodeCard({
    super.key,
    required this.nodeId,
    required this.title,
    required this.leading,
    required this.incoming,
    required this.outgoing,
    required this.selected,
    required this.deleteKey,
    required this.deleteTooltip,
    required this.onDelete,
    this.runtimeFlag,
    required this.children,
  });

  @override
  State<GraphNodeCard> createState() => _GraphNodeCardState();
}

class _GraphNodeCardState extends State<GraphNodeCard> {
  bool _hovered = false;

  @override
  Widget build(BuildContext context) {
    final colors = Theme.of(context).colorScheme;
    final start = widget.incoming == 0;
    final end = widget.outgoing == 0;
    final border = widget.selected
        ? colors.primary
        : _hovered
        ? colors.outline
        : colors.outlineVariant;
    return MouseRegion(
      onEnter: (_) => setState(() => _hovered = true),
      onExit: (_) => setState(() => _hovered = false),
      child: Stack(
        clipBehavior: Clip.none,
        alignment: Alignment.topCenter,
        children: [
          Positioned.fill(
            top: 14,
            bottom: 14,
            child: Material(
              color: colors.surfaceContainer,
              surfaceTintColor: Colors.transparent,
              elevation: _hovered || widget.selected ? 5 : 2,
              shape: RoundedRectangleBorder(
                borderRadius: BorderRadius.circular(12),
                side: BorderSide(
                  color: border,
                  width: widget.selected ? 2 : 1.25,
                ),
              ),
              clipBehavior: Clip.antiAlias,
              child: Column(
                crossAxisAlignment: CrossAxisAlignment.stretch,
                children: [_buildHeader(colors), ...widget.children],
              ),
            ),
          ),
          if (start || end)
            Positioned(
              top: -8,
              left: 14,
              child: Row(
                children: [
                  if (start)
                    const GraphCornerFlag(
                      icon: Icons.start_rounded,
                      label: 'Start',
                      color: Color(0xFF80DDB1),
                    ),
                  if (start && end) const SizedBox(width: 4),
                  if (end)
                    GraphCornerFlag(
                      icon: Icons.flag_outlined,
                      label: 'End',
                      color: colors.error,
                    ),
                ],
              ),
            ),
          if (widget.runtimeFlag != null)
            Positioned(top: -8, right: 14, child: widget.runtimeFlag!),
          Positioned(
            top: 0,
            child: GraphConnectorHandle(
              nodeId: widget.nodeId,
              side: GraphConnectorSide.top,
              connected: !start,
            ),
          ),
          Positioned(
            bottom: 0,
            child: GraphConnectorHandle(
              nodeId: widget.nodeId,
              side: GraphConnectorSide.bottom,
              connected: !end,
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildHeader(ColorScheme colors) {
    return GraphNodeDragHandle(
      nodeId: widget.nodeId,
      child: Container(
        height: 48,
        padding: const EdgeInsets.symmetric(horizontal: 4),
        color: widget.selected
            ? Color.alphaBlend(
                colors.primary.withAlpha(32),
                colors.surfaceContainerHigh,
              )
            : colors.surfaceContainerHigh,
        child: Row(
          children: [
            SizedBox(width: 42, child: Center(child: widget.leading)),
            Expanded(
              child: Text(
                widget.title,
                maxLines: 2,
                overflow: TextOverflow.ellipsis,
                style: TextStyle(
                  fontSize: 15,
                  height: 1.15,
                  fontWeight: FontWeight.w600,
                  letterSpacing: -0.15,
                  color: colors.onSurface,
                ),
              ),
            ),
            GraphCountBadge(
              icon: Icons.call_received_rounded,
              count: widget.incoming,
              tooltip: '${widget.incoming} incoming branches',
            ),
            GraphCountBadge(
              icon: Icons.call_made_rounded,
              count: widget.outgoing,
              tooltip: '${widget.outgoing} outgoing branches',
            ),
            IconButton(
              key: widget.deleteKey,
              tooltip: widget.deleteTooltip,
              onPressed: widget.onDelete,
              style: ButtonStyle(
                foregroundColor: WidgetStateProperty.resolveWith((states) {
                  if (states.contains(WidgetState.disabled)) {
                    return null;
                  }
                  if (states.contains(WidgetState.hovered) ||
                      states.contains(WidgetState.focused)) {
                    return colors.error;
                  }
                  return colors.onSurfaceVariant;
                }),
                overlayColor: WidgetStatePropertyAll(
                  colors.error.withAlpha(24),
                ),
              ),
              icon: const Icon(Icons.delete_outline, size: 20),
            ),
          ],
        ),
      ),
    );
  }
}
