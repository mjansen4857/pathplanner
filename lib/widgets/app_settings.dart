import 'dart:io';

import 'package:material_ui/material_ui.dart';
import 'package:flutter/services.dart';
import 'package:flutter_colorpicker/flutter_colorpicker.dart';
import 'package:path/path.dart';
import 'package:path_provider/path_provider.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/widgets/dialogs/edit_field_dialog.dart';
import 'package:pathplanner/widgets/dialogs/import_field_dialog.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:pathplanner/widgets/keyboard_shortcuts.dart';
import 'package:pathplanner/widgets/legacy_material_bridge.dart';
import 'package:pathplanner/widgets/number_text_field.dart';
import 'package:shared_preferences/shared_preferences.dart';

class AppSettings extends StatefulWidget {
  final VoidCallback onSettingsChanged;
  final ValueChanged<FieldImage> onFieldSelected;
  final List<FieldImage> fieldImages;
  final FieldImage selectedField;
  final SharedPreferences prefs;
  final ValueChanged<Color> onTeamColorChanged;

  const AppSettings({
    super.key,
    required this.onSettingsChanged,
    required this.onFieldSelected,
    required this.fieldImages,
    required this.selectedField,
    required this.prefs,
    required this.onTeamColorChanged,
  });

  @override
  State<AppSettings> createState() => _AppSettingsState();
}

class _AppSettingsState extends State<AppSettings> {
  late num _defaultMaxVel;
  late num _defaultMaxAngVel;
  late num _defaultMaxAngAccel;
  late FieldImage _selectedField;
  late Color _teamColor;
  late String _pplibClientHost;

  @override
  void initState() {
    super.initState();

    _defaultMaxVel =
        widget.prefs.getDouble(PrefsKeys.defaultMaxVel) ??
        Defaults.defaultMaxVel;
    _defaultMaxAngVel =
        widget.prefs.getDouble(PrefsKeys.defaultMaxAngVel) ??
        Defaults.defaultMaxAngVel;
    _defaultMaxAngAccel =
        widget.prefs.getDouble(PrefsKeys.defaultMaxAngAccel) ??
        Defaults.defaultMaxAngAccel;
    // PathPlanner's active editor only supports swerve robots. Keep this
    // compatibility preference normalized because robot-side settings readers
    // still expect the key to be present.
    widget.prefs.setBool(PrefsKeys.holonomicMode, true);
    _selectedField = widget.selectedField;
    _teamColor = Color(
      widget.prefs.getInt(PrefsKeys.teamColor) ?? Defaults.teamColor,
    );
    _pplibClientHost =
        widget.prefs.getString(PrefsKeys.ntServerAddress) ??
        Defaults.ntServerAddress;
  }

  @override
  Widget build(BuildContext context) {
    return SingleChildScrollView(
      child: Column(
        mainAxisSize: MainAxisSize.min,
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          _sectionTitle(context, 'Default Constraints:'),
          const SizedBox(height: 12),
          NumberTextField(
            initialValue: _defaultMaxVel,
            label: 'Max Velocity (M/S)',
            minValue: 0.1,
            onSubmitted: (value) {
              if (value != null) {
                widget.prefs.setDouble(
                  PrefsKeys.defaultMaxVel,
                  value.toDouble(),
                );
                setState(() {
                  _defaultMaxVel = value;
                });
              }
              widget.onSettingsChanged();
            },
          ),
          const SizedBox(height: 12),
          Row(
            children: [
              Expanded(
                child: NumberTextField(
                  initialValue: _defaultMaxAngVel,
                  label: 'Max Angular Velocity (Deg/S)',
                  minValue: 0.1,
                  onSubmitted: (value) {
                    if (value != null) {
                      widget.prefs.setDouble(
                        PrefsKeys.defaultMaxAngVel,
                        value.toDouble(),
                      );
                      setState(() {
                        _defaultMaxAngVel = value;
                      });
                    }
                    widget.onSettingsChanged();
                  },
                ),
              ),
              const SizedBox(width: 8),
              Expanded(
                child: NumberTextField(
                  initialValue: _defaultMaxAngAccel,
                  label: 'Max Angular Accel (Deg/S²)',
                  minValue: 0.1,
                  onSubmitted: (value) {
                    if (value != null) {
                      widget.prefs.setDouble(
                        PrefsKeys.defaultMaxAngAccel,
                        value.toDouble(),
                      );
                      setState(() {
                        _defaultMaxAngAccel = value;
                      });
                    }
                    widget.onSettingsChanged();
                  },
                ),
              ),
            ],
          ),
          const SizedBox(height: 12),
          Row(
            crossAxisAlignment: CrossAxisAlignment.start,
            children: [
              Expanded(child: _buildFieldImageDropdown(context)),
              const SizedBox(width: 8),
              Expanded(child: _buildThemeColorPicker(context)),
            ],
          ),
          const SizedBox(height: 12),
          _sectionTitle(context, 'PPLib Telemetry:'),
          const SizedBox(height: 12),
          _buildTextField(
            context,
            'roboRIO IP (10.TE.AM.2)',
            (value) {
              // Check if valid IP
              try {
                Uri.parseIPv4Address(value);

                widget.prefs.setString(PrefsKeys.ntServerAddress, value);
                setState(() {
                  _pplibClientHost = value;
                });
                widget.onSettingsChanged();
              } catch (_) {
                setState(() {});
              }
            },
            _pplibClientHost,
            null,
          ),
        ],
      ),
    );
  }

  Widget _sectionTitle(BuildContext context, String label) {
    return Text(
      label,
      style: TextStyle(
        fontSize: 14,
        fontWeight: FontWeight.w600,
        color: Theme.of(context).colorScheme.primary,
      ),
    );
  }

  Widget _buildTextField(
    BuildContext context,
    String label,
    ValueChanged<String>? onSubmitted,
    String text,
    TextInputFormatter? formatter,
  ) {
    final controller = TextEditingController(text: text)
      ..selection = TextSelection.fromPosition(
        TextPosition(offset: text.length),
      );

    return SizedBox(
      height: 42,
      child: Focus(
        skipTraversal: true,
        onFocusChange: (hasFocus) {
          if (!hasFocus) {
            if (onSubmitted != null && controller.text.isNotEmpty) {
              onSubmitted.call(controller.text);
            }
          }
        },
        child: TextField(
          controller: controller,
          inputFormatters: [?formatter],
          style: Theme.of(context).textTheme.bodyMedium,
          decoration: InputDecoration(
            contentPadding: const EdgeInsets.fromLTRB(8, 4, 8, 4),
            labelText: label,
          ),
        ),
      ),
    );
  }

  Widget _buildFieldImageDropdown(BuildContext context) {
    ColorScheme colorScheme = Theme.of(context).colorScheme;

    return Column(
      crossAxisAlignment: CrossAxisAlignment.start,
      children: [
        _sectionTitle(context, 'Field Image:'),
        const SizedBox(height: 8),
        SizedBox(
          height: 42,
          child: InputDecorator(
            decoration: const InputDecoration(
              contentPadding: EdgeInsets.symmetric(horizontal: 8),
            ),
            child: ExcludeFocus(
              child: DropdownButtonHideUnderline(
                child: DropdownButton<FieldImage?>(
                  borderRadius: BorderRadius.circular(8),
                  value: _selectedField,
                  isExpanded: true,
                  isDense: true,
                  style: Theme.of(context).textTheme.bodyMedium,
                  onChanged: (FieldImage? newValue) {
                    if (newValue != null) {
                      setState(() {
                        _selectedField = newValue;
                      });
                      widget.onFieldSelected(newValue);
                    } else {
                      _showFieldImportDialog(context);
                    }
                  },
                  items: [
                    for (final field in widget.fieldImages)
                      DropdownMenuItem<FieldImage>(
                        value: field,
                        child: Text(
                          field.name,
                          maxLines: 1,
                          overflow: TextOverflow.ellipsis,
                        ),
                      ),
                    const DropdownMenuItem<FieldImage?>(
                      value: null,
                      child: Text('Import Custom...'),
                    ),
                  ],
                ),
              ),
            ),
          ),
        ),
        Visibility(
          visible: _selectedField.isCustom,
          child: Row(
            children: [
              TextButton.icon(
                onPressed: () {
                  showDialog(
                    context: context,
                    builder: (context) {
                      return EditFieldDialog(fieldImage: _selectedField);
                    },
                  );
                },
                icon: const Icon(Icons.edit_outlined, size: 16),
                label: const Text('Edit'),
              ),
              const SizedBox(width: 8),
              TextButton.icon(
                onPressed: () {
                  showDialog(
                    context: context,
                    builder: (context) {
                      return AlertDialog(
                        title: const Text('Delete Custom Field Image'),
                        content: Text(
                          'Are you sure you want to delete the custom field "${_selectedField.name}"? This cannot be undone.',
                        ),
                        actions: [
                          TextButton(
                            style: TextButton.styleFrom(
                              foregroundColor: colorScheme.error,
                            ),
                            onPressed: () async {
                              Navigator.of(context).pop();

                              Directory appDir =
                                  await getApplicationSupportDirectory();
                              Directory imagesDir = Directory(
                                join(appDir.path, 'custom_fields'),
                              );
                              File imageFile = File(
                                join(
                                  imagesDir.path,
                                  '${_selectedField.name}_${_selectedField.pixelsPerMeter.toStringAsFixed(2)}.${_selectedField.extension}',
                                ),
                              );

                              await imageFile.delete();
                              widget.fieldImages.remove(_selectedField);
                              setState(() {
                                _selectedField = FieldImage.defaultField;
                              });
                              widget.onFieldSelected(FieldImage.defaultField);
                            },
                            child: const Text('Confirm'),
                          ),
                        ],
                      );
                    },
                  );
                },
                icon: const Icon(Icons.delete_outline, size: 16),
                style: TextButton.styleFrom(foregroundColor: colorScheme.error),
                label: const Text('Delete'),
              ),
            ],
          ),
        ),
      ],
    );
  }

  Widget _buildThemeColorPicker(BuildContext context) {
    final colors = Theme.of(context).colorScheme;
    return Column(
      crossAxisAlignment: CrossAxisAlignment.start,
      children: [
        _sectionTitle(context, 'Theme Color:'),
        const SizedBox(height: 8),
        SizedBox(
          height: 42,
          child: ElevatedButton(
            onPressed: () {
              showDialog(
                context: context,
                barrierColor: colors.scrim.withAlpha(100),
                builder: (BuildContext context) {
                  // Leave room for the picker's fixed-width sliders beside the
                  // palette, even at the minimum desktop window size.
                  final size = MediaQuery.sizeOf(context);
                  final paletteWidth = size.width > size.height
                      ? (size.width - 448).clamp(180.0, 280.0)
                      : 280.0;
                  return AlertDialog(
                    title: const Text('Pick Theme Color'),
                    titlePadding: const EdgeInsets.fromLTRB(20, 16, 20, 0),
                    contentPadding: const EdgeInsets.all(20),
                    content: Padding(
                      padding: const EdgeInsets.symmetric(vertical: 4.0),
                      child: SingleChildScrollView(
                        child: LegacyMaterialBridge(
                          child: ColorPicker(
                            pickerColor: _teamColor,
                            colorPickerWidth: paletteWidth,
                            pickerAreaBorderRadius: BorderRadius.circular(8),
                            displayThumbColor: true,
                            enableAlpha: false,
                            hexInputBar: true,
                            onColorChanged: (Color color) {
                              setState(() {
                                _teamColor = color;
                              });
                              widget.onTeamColorChanged(_teamColor);
                            },
                          ),
                        ),
                      ),
                    ),
                    actions: [
                      TextButton(
                        onPressed: () {
                          setState(() {
                            _teamColor = const Color(Defaults.teamColor);
                            widget.onTeamColorChanged(_teamColor);
                          });
                        },
                        child: const Text('Reset'),
                      ),
                      FilledButton(
                        onPressed: Navigator.of(context).pop,
                        child: const Text('Close'),
                      ),
                    ],
                  );
                },
              );
            },
            style: ElevatedButton.styleFrom(
              backgroundColor: colors.surface.withAlpha(180),
              foregroundColor: colors.onSurface,
              elevation: 0,
              side: BorderSide(color: colors.outlineVariant),
              padding: const EdgeInsets.symmetric(horizontal: 12),
              shape: RoundedRectangleBorder(
                borderRadius: BorderRadius.circular(8),
              ),
            ),
            child: Row(
              children: [
                Container(
                  width: 22,
                  height: 22,
                  decoration: BoxDecoration(
                    color: _teamColor,
                    borderRadius: BorderRadius.circular(5),
                    border: Border.all(color: Colors.white24),
                  ),
                ),
                const SizedBox(width: 10),
                Text(
                  colorToHex(
                    _teamColor,
                    enableAlpha: false,
                    includeHashSign: true,
                  ),
                ),
                const Spacer(),
                Icon(
                  Icons.edit_outlined,
                  size: 18,
                  color: colors.onSurfaceVariant,
                ),
              ],
            ),
          ),
        ),
      ],
    );
  }

  void _showFieldImportDialog(BuildContext context) {
    showDialog(
      context: context,
      builder: (BuildContext context) {
        return ImportFieldDialog(
          onImport: (String name, double pixelsPerMeter, File imageFile) async {
            for (FieldImage image in widget.fieldImages) {
              if (image.name == name) {
                showDialog(
                  context: context,
                  builder: (BuildContext context) {
                    return KeyBoardShortcuts(
                      keysToPress: {LogicalKeyboardKey.enter},
                      onKeysPressed: () => Navigator.of(context).pop(),
                      child: AlertDialog(
                        title: const Text('Failed to Import Field'),
                        content: Text(
                          'Field with the name "$name" already exists.',
                        ),
                        actions: [
                          TextButton(
                            onPressed: () => Navigator.of(context).pop(),
                            child: const Text('OK'),
                          ),
                        ],
                      ),
                    );
                  },
                );
                return;
              }
            }

            Directory appDir = await getApplicationSupportDirectory();
            Directory imagesDir = Directory(join(appDir.path, 'custom_fields'));

            imagesDir.createSync(recursive: true);

            String imageExtension = imageFile.path.split('.').last;
            String importedPath = join(
              imagesDir.path,
              '${name}_${pixelsPerMeter.toStringAsFixed(2)}.$imageExtension',
            );

            await imageFile.copy(importedPath);

            FieldImage newField = FieldImage.custom(File(importedPath));

            widget.onFieldSelected(newField);
          },
        );
      },
    );
  }
}
