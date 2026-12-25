import 'dart:io';

import 'package:file_selector/file_selector.dart';
import 'package:material_ui/material_ui.dart';
import 'package:flutter/services.dart';
import 'package:pathplanner/widgets/keyboard_shortcuts.dart';

class ImportFieldDialog extends StatefulWidget {
  final Function(String name, double pixelsPerMeter, File imageFile) onImport;

  const ImportFieldDialog({required this.onImport, super.key});

  @override
  State<ImportFieldDialog> createState() => _ImportFieldDialogState();
}

class _ImportFieldDialogState extends State<ImportFieldDialog> {
  late TextEditingController _nameController;
  late TextEditingController _ppmController;
  File? _selectedFile;

  @override
  void initState() {
    super.initState();

    _nameController = TextEditingController(text: 'Custom Field');
    _nameController.selection = TextSelection.fromPosition(
      TextPosition(offset: _nameController.text.length),
    );

    _ppmController = TextEditingController(text: '100');
    _ppmController.selection = TextSelection.fromPosition(
      TextPosition(offset: _ppmController.text.length),
    );
  }

  @override
  Widget build(BuildContext context) {
    final colorScheme = Theme.of(context).colorScheme;
    final filename = _selectedFile?.path.split(Platform.pathSeparator).last;

    return KeyBoardShortcuts(
      keysToPress: {LogicalKeyboardKey.enter},
      onKeysPressed: () => confirm(context),
      child: AlertDialog(
        title: const Text('Import Custom Field'),
        content: Column(
          mainAxisSize: MainAxisSize.min,
          children: [
            Row(
              children: [
                SizedBox(
                  height: 42,
                  width: 200,
                  child: TextField(
                    controller: _nameController,
                    inputFormatters: [
                      FilteringTextInputFormatter.deny(
                        RegExp('["*<>?|/:\\\\]'),
                      ),
                    ],
                    style: Theme.of(context).textTheme.bodyMedium,
                    decoration: const InputDecoration(
                      contentPadding: EdgeInsets.fromLTRB(12, 4, 12, 4),
                      labelText: 'Field Name',
                    ),
                  ),
                ),
                const SizedBox(width: 12),
                SizedBox(
                  height: 42,
                  width: 200,
                  child: TextField(
                    controller: _ppmController,
                    inputFormatters: [
                      FilteringTextInputFormatter.allow(
                        RegExp(r'(^\d*\.?\d*)'),
                      ),
                    ],
                    style: Theme.of(context).textTheme.bodyMedium,
                    decoration: const InputDecoration(
                      contentPadding: EdgeInsets.fromLTRB(12, 4, 12, 4),
                      labelText: 'Pixels Per Meter',
                    ),
                  ),
                ),
              ],
            ),
            const SizedBox(height: 16),
            Row(
              children: [
                const Text('Image: '),
                Expanded(
                  child: filename == null
                      ? const Text('None Selected')
                      : Tooltip(
                          message: filename,
                          child: Text(
                            filename,
                            maxLines: 1,
                            overflow: TextOverflow.ellipsis,
                            style: TextStyle(color: colorScheme.primary),
                          ),
                        ),
                ),
                const SizedBox(width: 12),
                OutlinedButton.icon(
                  icon: const Icon(Icons.folder_open, size: 18),
                  onPressed: () async {
                    const typeGroup = XTypeGroup(
                      label: 'images',
                      extensions: ['jpg', 'png'],
                    );
                    final file = await openFile(
                      acceptedTypeGroups: [typeGroup],
                      initialDirectory: Directory.current.path,
                    );

                    if (file != null) {
                      setState(() {
                        _selectedFile = File(file.path);
                      });
                    }
                  },
                  label: const Text('Choose File'),
                ),
              ],
            ),
          ],
        ),
        actions: [
          TextButton(
            onPressed: () {
              Navigator.of(context).pop();
            },
            child: const Text('Cancel'),
          ),
          FilledButton(
            onPressed: () => confirm(context),
            child: const Text('Confirm'),
          ),
        ],
      ),
    );
  }

  void confirm(BuildContext context) {
    if (_nameController.text.isNotEmpty &&
        _nameController.text.isNotEmpty &&
        _selectedFile != null) {
      Navigator.of(context).pop();
      widget.onImport.call(
        _nameController.text,
        double.parse(_ppmController.text),
        _selectedFile!,
      );
    }
  }
}
