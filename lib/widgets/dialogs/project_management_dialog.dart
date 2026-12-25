import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/services/project_condition_registry.dart';
import 'package:pathplanner/services/project_event_registry.dart';

class ProjectManagementDialog extends StatelessWidget {
  final void Function(String, String?) onEventChanged;
  final void Function(String, String?) onConditionChanged;

  const ProjectManagementDialog({
    super.key,
    required this.onEventChanged,
    required this.onConditionChanged,
  });

  @override
  Widget build(BuildContext context) {
    return DefaultTabController(
      length: 2,
      child: AlertDialog(
        titlePadding: const EdgeInsets.fromLTRB(20, 12, 20, 0),
        title: const TabBar(
          tabs: [
            Tab(text: 'Events'),
            Tab(text: 'Conditions'),
          ],
        ),
        contentPadding: const EdgeInsets.fromLTRB(20, 8, 20, 12),
        content: SizedBox(
          width: 560,
          height: 320,
          child: TabBarView(
            children: [
              _NamesTab(
                label: 'Event',
                names: ProjectEventRegistry.events,
                onChanged: onEventChanged,
                removeMessage: (name) =>
                    'Are you sure you want to remove the event "$name"? This cannot be undone.',
              ),
              _NamesTab(
                label: 'Condition',
                names: ProjectConditionRegistry.conditions,
                onChanged: onConditionChanged,
                removeMessage: (name) =>
                    'Remove the condition "$name"? Branches that use it will remain in place with an unset condition.',
              ),
            ],
          ),
        ),
        actions: [
          FilledButton(
            onPressed: () => Navigator.of(context).pop(),
            child: const Text('Close'),
          ),
        ],
      ),
    );
  }
}

class _NamesTab extends StatefulWidget {
  final String label;
  final Set<String> names;
  final void Function(String oldName, String? newName) onChanged;
  final String Function(String name) removeMessage;

  const _NamesTab({
    required this.label,
    required this.names,
    required this.onChanged,
    required this.removeMessage,
  });

  @override
  State<_NamesTab> createState() => _NamesTabState();
}

class _NamesTabState extends State<_NamesTab> {
  @override
  Widget build(BuildContext context) {
    final theme = Theme.of(context);
    final colors = theme.colorScheme;
    final names = widget.names.where((name) => name.isNotEmpty).toList()
      ..sort();
    if (names.isEmpty) {
      return Center(
        child: Text(
          'No ${widget.label}s in Project',
          style: theme.textTheme.bodyMedium?.copyWith(
            color: colors.onSurfaceVariant,
          ),
        ),
      );
    }
    return ListView.separated(
      padding: EdgeInsets.zero,
      itemCount: names.length,
      separatorBuilder: (_, _) =>
          Divider(height: 1, color: colors.outlineVariant.withAlpha(110)),
      itemBuilder: (context, index) {
        final name = names[index];
        return ListTile(
          contentPadding: const EdgeInsets.only(left: 8, right: 4),
          minTileHeight: 52,
          title: Text(name, style: theme.textTheme.bodyLarge),
          trailing: Row(
            mainAxisSize: MainAxisSize.min,
            children: [
              IconButton(
                tooltip: 'Rename ${widget.label.toLowerCase()}',
                onPressed: () => _showRenameDialog(name),
                icon: const Icon(Icons.edit_outlined, size: 18),
              ),
              IconButton(
                tooltip: 'Remove ${widget.label.toLowerCase()}',
                onPressed: () => _showDeleteDialog(name),
                color: colors.error,
                icon: const Icon(Icons.delete_outline, size: 20),
              ),
            ],
          ),
        );
      },
    );
  }

  Future<void> _showDeleteDialog(String name) async {
    final confirmed = await showDialog<bool>(
      context: context,
      builder: (context) => ProjectRemovalDialog(
        title: 'Remove ${widget.label}',
        message: widget.removeMessage(name),
        cancelLabel: 'Cancel',
        confirmLabel: 'Confirm',
      ),
    );

    if (confirmed == true && mounted) {
      widget.onChanged(name, null);
      setState(() => widget.names.remove(name));
    }
  }

  Future<void> _showRenameDialog(String originalName) async {
    final newName = await showDialog<String>(
      context: context,
      builder: (context) =>
          _RenameDialog(label: widget.label, originalName: originalName),
    );

    if (!mounted || newName == null || newName == originalName) {
      return;
    }
    if (newName.isEmpty) {
      _showMessage('${widget.label} names cannot be empty');
      return;
    }
    if (widget.names.contains(newName)) {
      _showMessage(
        'The ${widget.label.toLowerCase()} "$newName" already exists',
      );
      return;
    }

    widget.onChanged(originalName, newName);
    setState(() {
      widget.names
        ..remove(originalName)
        ..add(newName);
    });
  }

  void _showMessage(String message) {
    ScaffoldMessenger.of(context)
        .showSnackBar(SnackBar(content: Text(message)));
  }
}

class _RenameDialog extends StatefulWidget {
  final String label;
  final String originalName;

  const _RenameDialog({required this.label, required this.originalName});

  @override
  State<_RenameDialog> createState() => _RenameDialogState();
}

class _RenameDialogState extends State<_RenameDialog> {
  late final TextEditingController _controller;

  @override
  void initState() {
    super.initState();
    _controller = TextEditingController(text: widget.originalName);
  }

  @override
  void dispose() {
    _controller.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return AlertDialog(
      title: Text('Rename ${widget.label}'),
      content: SizedBox(
        width: 400,
        child: TextField(
          controller: _controller,
          autofocus: true,
          decoration: InputDecoration(labelText: '${widget.label} Name'),
          onSubmitted: (value) => Navigator.of(context).pop(value.trim()),
        ),
      ),
      actions: [
        TextButton(
          onPressed: () => Navigator.of(context).pop(),
          child: const Text('Cancel'),
        ),
        FilledButton(
          onPressed: () => Navigator.of(context).pop(_controller.text.trim()),
          child: const Text('Confirm'),
        ),
      ],
    );
  }
}

/// Shared confirmation for deleting project files, folders and named actions.
class ProjectRemovalDialog extends StatelessWidget {
  final String title;
  final String message;
  final String cancelLabel;
  final String confirmLabel;

  const ProjectRemovalDialog({
    super.key,
    required this.title,
    required this.message,
    this.cancelLabel = 'CANCEL',
    this.confirmLabel = 'DELETE',
  });

  @override
  Widget build(BuildContext context) {
    final colors = Theme.of(context).colorScheme;
    return AlertDialog(
      title: Text(title),
      scrollable: true,
      content: SizedBox(width: 420, child: Text(message)),
      actions: [
        TextButton(
          onPressed: () => Navigator.of(context).pop(false),
          child: Text(cancelLabel),
        ),
        FilledButton(
          style: FilledButton.styleFrom(
            backgroundColor: colors.error,
            foregroundColor: colors.onError,
          ),
          onPressed: () => Navigator.of(context).pop(true),
          child: Text(confirmLabel),
        ),
      ],
    );
  }
}
