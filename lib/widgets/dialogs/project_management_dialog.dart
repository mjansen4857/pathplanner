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
    final colors = Theme.of(context).colorScheme;
    return DefaultTabController(
      length: 2,
      child: AlertDialog(
        backgroundColor: colors.surface,
        surfaceTintColor: colors.surfaceTint,
        title: const TabBar(
          tabs: [
            Tab(text: 'Events'),
            Tab(text: 'Conditions'),
          ],
        ),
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
          TextButton(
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
    final names = widget.names.where((name) => name.isNotEmpty).toList()
      ..sort();
    if (names.isEmpty) {
      return Center(child: Text('No ${widget.label}s in Project'));
    }
    return ListView(
      children: [
        for (final name in names)
          ListTile(
            title: Text(name),
            trailing: Row(
              mainAxisSize: MainAxisSize.min,
              children: [
                IconButton(
                  tooltip: 'Rename ${widget.label.toLowerCase()}',
                  onPressed: () => _showRenameDialog(name),
                  icon: const Icon(Icons.edit),
                ),
                IconButton(
                  tooltip: 'Remove ${widget.label.toLowerCase()}',
                  onPressed: () => _showDeleteDialog(name),
                  icon: Icon(
                    Icons.delete_forever_rounded,
                    color: Theme.of(context).colorScheme.error,
                  ),
                ),
              ],
            ),
          ),
      ],
    );
  }

  Future<void> _showDeleteDialog(String name) async {
    final confirmed = await showDialog<bool>(
      context: context,
      builder: (context) {
        final colorScheme = Theme.of(context).colorScheme;
        return AlertDialog(
          backgroundColor: colorScheme.surface,
          surfaceTintColor: colorScheme.surfaceTint,
          title: Text('Remove ${widget.label}'),
          content: Text(widget.removeMessage(name)),
          actions: [
            TextButton(
              onPressed: () => Navigator.of(context).pop(false),
              child: const Text('Cancel'),
            ),
            TextButton(
              onPressed: () => Navigator.of(context).pop(true),
              child: const Text('Confirm'),
            ),
          ],
        );
      },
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
    final colorScheme = Theme.of(context).colorScheme;
    return AlertDialog(
      backgroundColor: colorScheme.surface,
      surfaceTintColor: colorScheme.surfaceTint,
      title: Text('Rename ${widget.label}'),
      content: SizedBox(
        width: 400,
        child: TextField(
          controller: _controller,
          autofocus: true,
          decoration: InputDecoration(
            labelText: '${widget.label} Name',
            border: const OutlineInputBorder(),
          ),
          onSubmitted: (value) => Navigator.of(context).pop(value.trim()),
        ),
      ),
      actions: [
        TextButton(
          onPressed: () => Navigator.of(context).pop(),
          child: const Text('Cancel'),
        ),
        TextButton(
          onPressed: () => Navigator.of(context).pop(_controller.text.trim()),
          child: const Text('Confirm'),
        ),
      ],
    );
  }
}
