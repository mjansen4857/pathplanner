import 'dart:ui';

import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/conditional_widget.dart';
import 'package:pathplanner/widgets/dialogs/project_management_dialog.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:pathplanner/widgets/mini_path_preview.dart';
import 'package:pathplanner/widgets/renamable_title.dart';

class ProjectItemCard extends StatefulWidget {
  final String name;
  final FieldImage fieldImage;
  final List<List<Translation2d>> paths;
  final List<Translation2d>? startPoints;
  final List<Translation2d>? endPoints;
  final VoidCallback onOpened;
  final VoidCallback? onDuplicated;
  final VoidCallback? onDeleted;
  final ValueChanged<String>? onRenamed;
  final bool compact;
  final String? warningMessage;

  const ProjectItemCard({
    super.key,
    required this.name,
    required this.fieldImage,
    required this.paths,
    this.startPoints,
    this.endPoints,
    required this.onOpened,
    this.onDuplicated,
    this.onDeleted,
    this.onRenamed,
    this.compact = false,
    this.warningMessage,
  });

  @override
  State<ProjectItemCard> createState() => _ProjectItemCardState();
}

class _ProjectItemCardState extends State<ProjectItemCard> {
  bool _hovering = false;

  @override
  Widget build(BuildContext context) {
    ColorScheme colorScheme = Theme.of(context).colorScheme;
    final hoverDuration = MediaQuery.disableAnimationsOf(context)
        ? Duration.zero
        : const Duration(milliseconds: 150);

    return Stack(
      children: [
        Card(
          clipBehavior: Clip.antiAlias,
          elevation: 0,
          color: colorScheme.surfaceContainerLow,
          shape: RoundedRectangleBorder(
            borderRadius: BorderRadius.circular(10),
            side: BorderSide(
              color: _hovering
                  ? colorScheme.primary
                  : colorScheme.outlineVariant.withAlpha(150),
            ),
          ),
          child: Column(
            children: [
              Expanded(
                flex: 4,
                child: Container(
                  height: 38,
                  color: colorScheme.surfaceBright,
                  child: Row(
                    children: [
                      const SizedBox(width: 4),
                      Expanded(
                        child: FittedBox(
                          fit: BoxFit.scaleDown,
                          alignment: Alignment.centerLeft,
                          child: RenamableTitle(
                            title: widget.name,
                            textStyle: const TextStyle(
                              fontSize: 15,
                              height: 1.2,
                              fontWeight: FontWeight.w500,
                            ),
                            contentPadding: EdgeInsets.symmetric(
                              horizontal: widget.compact ? 4 : 10,
                            ),
                            onRename: widget.onRenamed,
                          ),
                        ),
                      ),
                      SizedBox(
                        width: widget.compact ? 28 : 36,
                        child: PopupMenuButton<String>(
                          tooltip: '',
                          position: PopupMenuPosition.under,
                          clipBehavior: Clip.antiAlias,
                          iconColor: colorScheme.onSurfaceVariant,
                          iconSize: 18,
                          padding: EdgeInsets.zero,
                          onSelected: (value) {
                            if (value == 'duplicate') {
                              widget.onDuplicated?.call();
                            } else if (value == 'delete') {
                              _showDeleteDialog();
                            }
                          },
                          itemBuilder: (_) => [
                            const PopupMenuItem(
                              value: 'duplicate',
                              height: 40,
                              child: Row(
                                children: [
                                  Icon(Icons.copy, size: 18),
                                  SizedBox(width: 12),
                                  Text('Duplicate'),
                                ],
                              ),
                            ),
                            PopupMenuItem(
                              value: 'delete',
                              height: 40,
                              child: Row(
                                children: [
                                  Icon(
                                    Icons.delete_outline,
                                    size: 18,
                                    color: colorScheme.error,
                                  ),
                                  const SizedBox(width: 12),
                                  Text(
                                    'Delete',
                                    style: TextStyle(color: colorScheme.error),
                                  ),
                                ],
                              ),
                            ),
                          ],
                        ),
                      ),
                    ],
                  ),
                ),
              ),
              ConditionalWidget(
                condition: widget.compact,
                trueChild: Expanded(
                  flex: 5,
                  child: InkWell(
                    onTap: widget.onOpened,
                    hoverColor: colorScheme.primary.withAlpha(18),
                    child: Row(
                      mainAxisAlignment: MainAxisAlignment.center,
                      children: [
                        Icon(
                          Icons.edit_outlined,
                          size: 16,
                          color: colorScheme.primary,
                        ),
                        const SizedBox(width: 6),
                        Text(
                          'Edit',
                          style: TextStyle(
                            fontSize: 14,
                            fontWeight: FontWeight.w500,
                            color: colorScheme.primary,
                          ),
                        ),
                      ],
                    ),
                  ),
                ),
                falseChild: Expanded(
                  flex: 16,
                  child: MouseRegion(
                    cursor: SystemMouseCursors.click,
                    onEnter: (event) => setState(() {
                      _hovering = true;
                    }),
                    onExit: (event) => setState(() {
                      _hovering = false;
                    }),
                    child: GestureDetector(
                      onTap: widget.onOpened,
                      child: Container(
                        clipBehavior: Clip.hardEdge,
                        decoration: const BoxDecoration(),
                        child: Center(
                          child: Padding(
                            padding: const EdgeInsets.all(12.0),
                            child: Stack(
                              children: [
                                MiniPathsPreview(
                                  paths: widget.paths,
                                  startPoints: widget.startPoints,
                                  endPoints: widget.endPoints,
                                  fieldImage: widget.fieldImage,
                                ),
                                Positioned.fill(
                                  child: AnimatedOpacity(
                                    opacity: _hovering ? 1.0 : 0.0,
                                    curve: Curves.easeInOut,
                                    duration: hoverDuration,
                                    child: BackdropFilter(
                                      filter: ImageFilter.blur(
                                        sigmaX: 5.0,
                                        sigmaY: 5.0,
                                      ),
                                      child: Container(),
                                    ),
                                  ),
                                ),
                                Positioned.fill(
                                  child: Center(
                                    child: AnimatedScale(
                                      scale: _hovering ? 1.0 : 0.0,
                                      curve: Curves.easeInOut,
                                      duration: hoverDuration,
                                      child: Icon(
                                        Icons.edit_outlined,
                                        color: colorScheme.onSurface,
                                        size: 36,
                                      ),
                                    ),
                                  ),
                                ),
                              ],
                            ),
                          ),
                        ),
                      ),
                    ),
                  ),
                ),
              ),
            ],
          ),
        ),
        if (widget.warningMessage != null)
          Align(
            alignment: Alignment.bottomLeft,
            child: Padding(
              padding: widget.compact
                  ? const EdgeInsets.all(8.0)
                  : const EdgeInsets.all(12.0),
              child: Tooltip(
                message: widget.warningMessage,
                child: FittedBox(
                  child: Icon(
                    Icons.warning_amber_rounded,
                    size: widget.compact ? 20 : 26,
                    color: Colors.orange[300]!,
                    shadows: widget.compact
                        ? null
                        : const [Shadow(offset: Offset(2, 2), blurRadius: 4)],
                  ),
                ),
              ),
            ),
          ),
      ],
    );
  }

  Future<void> _showDeleteDialog() async {
    final confirmed = await showDialog<bool>(
      context: context,
      builder: (context) => ProjectRemovalDialog(
        title: 'Delete File',
        message:
            'Are you sure you want to delete the file: ${widget.name}? This cannot be undone.\n\nIf this is a path, any autos using it will have their reference to it removed.',
      ),
    );
    if (confirmed == true && mounted) widget.onDeleted?.call();
  }
}
