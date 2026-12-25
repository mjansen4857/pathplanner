import 'dart:convert';

import 'package:file/file.dart';
import 'package:file_selector/file_selector.dart';
import 'package:material_ui/material_ui.dart';
import 'package:path/path.dart';
import 'package:path_provider/path_provider.dart';
import 'package:pathplanner/pages/nav_grid_page.dart';
import 'package:pathplanner/pages/project/project_page.dart';
import 'package:pathplanner/pages/telemetry_page.dart';
import 'package:pathplanner/pages/welcome_page.dart';
import 'package:pathplanner/services/log.dart';
import 'package:pathplanner/services/pplib_telemetry.dart';
import 'package:pathplanner/services/project_condition_registry.dart';
import 'package:pathplanner/services/project_event_registry.dart';
import 'package:pathplanner/services/update_checker.dart';
import 'package:pathplanner/util/prefs.dart';
import 'package:pathplanner/widgets/custom_appbar.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:pathplanner/widgets/dialogs/settings_dialog.dart';
import 'package:pathplanner/widgets/pplib_update_card.dart';
import 'package:pathplanner/widgets/update_card.dart';
import 'package:shared_preferences/shared_preferences.dart';
import 'package:undo/undo.dart';
import 'package:url_launcher/url_launcher.dart';

class HomePage extends StatefulWidget {
  final String appVersion;
  final SharedPreferences prefs;
  final ValueChanged<Color> onTeamColorChanged;
  final FileSystem fs;
  final ChangeStack undoStack;
  final PPLibTelemetry telemetry;
  final UpdateChecker updateChecker;

  const HomePage({
    required this.appVersion,
    required this.prefs,
    required this.onTeamColorChanged,
    required this.fs,
    required this.undoStack,
    required this.telemetry,
    required this.updateChecker,
    super.key,
  });

  @override
  State<HomePage> createState() => _HomePageState();
}

class _HomePageState extends State<HomePage> with TickerProviderStateMixin {
  Directory? _projectDir;
  late Directory _pathplannerDir;
  final List<FieldImage> _fieldImages = FieldImage.offialFields();
  FieldImage? _fieldImage;
  late AnimationController _animController;
  late Animation<double> _scaleAnimation;
  final GlobalKey _key = GlobalKey();
  static const _settingsDir = 'settings.json';
  int _selectedPage = 0;
  final PageController _pageController = PageController();

  FileSystem get fs => widget.fs;

  @override
  void initState() {
    super.initState();

    _animController = AnimationController(
      vsync: this,
      duration: const Duration(milliseconds: 250),
    );
    _scaleAnimation = CurvedAnimation(
      parent: _animController,
      curve: Curves.ease,
    );

    _loadFieldImages().then((_) async {
      String? projectDir = widget.prefs.getString(PrefsKeys.currentProjectDir);

      while (true) {
        if (projectDir != null) {
          try {
            if (!fs.directory(projectDir).existsSync()) {
              projectDir = null;
            }
          } catch (e, stack) {
            Log.error('Failed to check if project exists', e, stack);
            projectDir = null;
          }
        }

        projectDir ??= await Navigator.push(
          _key.currentContext!,
          PageRouteBuilder(
            pageBuilder: (context, anim1, anim2) =>
                WelcomePage(appVersion: widget.appVersion),
            transitionDuration: Duration.zero,
            reverseTransitionDuration: Duration.zero,
          ),
        );

        try {
          await _initFromProjectDir(projectDir!);
          // Break from the loop if we've successfully loaded the project
          break;
        } catch (e, stack) {
          Log.error('Failed to initialize from project directory', e, stack);
        }
      }

      setState(() {
        String? selectedFieldName = widget.prefs.getString(
          PrefsKeys.fieldImage,
        );
        if (selectedFieldName != null) {
          for (FieldImage image in _fieldImages) {
            if (image.name == selectedFieldName) {
              _fieldImage = image;
              break;
            }
          }
        }
      });

      _animController.forward();

      if (!(widget.prefs.getBool(PrefsKeys.seen2026ResetPopup) ?? false) &&
          (_fieldImage?.name != 'Rebuilt') &&
          mounted) {
        showDialog(
          context: this.context,
          barrierDismissible: false,
          builder: (context) {
            return AlertDialog(
              scrollable: true,
              title: const Text('New Field Image Available'),
              content: const SizedBox(
                width: 400,
                child: Text(
                  'The 2026 field image is now available. Would you like to set your field image to the 2026 field and reset the navgrid to the new default?',
                ),
              ),
              actions: [
                TextButton(
                  onPressed: () {
                    Navigator.of(context).pop();
                    widget.prefs.setBool(PrefsKeys.seen2026ResetPopup, true);
                  },
                  child: const Text('No'),
                ),
                FilledButton(
                  onPressed: () async {
                    Navigator.of(context).pop();
                    widget.prefs.setBool(PrefsKeys.seen2026ResetPopup, true);
                    setState(() {
                      _fieldImage = FieldImage.defaultField;
                      widget.prefs.setString(
                        PrefsKeys.fieldImage,
                        _fieldImage!.name,
                      );
                    });

                    // Load default grid
                    String fileContent = await DefaultAssetBundle.of(
                      this.context,
                    ).loadString('resources/default_navgrid.json');
                    fs
                        .file(join(_pathplannerDir.path, 'navgrid.json'))
                        .writeAsString(fileContent);
                  },
                  child: const Text('Yes (Recommended)'),
                ),
              ],
            );
          },
        );
      }
    });
  }

  @override
  void dispose() {
    _pageController.dispose();

    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      key: _key,
      appBar: CustomAppBar(
        titleWidget: Text(
          _projectDir == null ? 'PathPlanner' : basename(_projectDir!.path),
          maxLines: 1,
          overflow: TextOverflow.ellipsis,
          style: const TextStyle(fontSize: 20, fontWeight: FontWeight.w500),
        ),
      ),
      drawer: _projectDir == null ? null : Builder(builder: _buildDrawer),
      body: ScaleTransition(scale: _scaleAnimation, child: _buildBody(context)),
    );
  }

  Widget _buildDrawer(BuildContext context) {
    final theme = Theme.of(context);
    final colors = theme.colorScheme;
    final connected = widget.telemetry.isConnected;

    return Theme(
      data: theme.copyWith(
        drawerTheme: const DrawerThemeData(
          shape: RoundedRectangleBorder(
            borderRadius: BorderRadius.horizontal(right: Radius.circular(12)),
          ),
        ),
        navigationDrawerTheme: NavigationDrawerThemeData(
          tileHeight: 46,
          indicatorSize: const Size.fromHeight(46),
          indicatorShape: RoundedRectangleBorder(
            borderRadius: BorderRadius.circular(10),
          ),
          indicatorColor: colors.primary.withAlpha(32),
          iconTheme: WidgetStateProperty.resolveWith(
            (states) => IconThemeData(
              size: 21,
              color: states.contains(WidgetState.selected)
                  ? colors.primary
                  : colors.onSurfaceVariant,
            ),
          ),
          labelTextStyle: WidgetStateProperty.resolveWith((states) {
            final selected = states.contains(WidgetState.selected);
            return theme.textTheme.labelLarge!.copyWith(
              fontSize: 15,
              fontWeight: selected ? FontWeight.w600 : FontWeight.w500,
              color: selected ? colors.primary : colors.onSurfaceVariant,
            );
          }),
        ),
      ),
      child: NavigationDrawer(
        selectedIndex: _selectedPage,
        onDestinationSelected: _handleDestinationSelected,
        backgroundColor: colors.surfaceContainerLow,
        tilePadding: const EdgeInsets.symmetric(horizontal: 12, vertical: 2),
        header: _buildDrawerHeader(colors),
        footer: _buildBottomButtons(colors),
        children: [
          const NavigationDrawerDestination(
            icon: Icon(Icons.folder_outlined),
            selectedIcon: Icon(Icons.folder_rounded),
            label: Text('Project Browser'),
          ),
          NavigationDrawerDestination(
            icon: Icon(
              connected ? Icons.lan : Icons.lan_outlined,
              color: connected ? Colors.green.shade300 : colors.error,
            ),
            label: const Text('Telemetry'),
          ),
          const NavigationDrawerDestination(
            icon: Icon(Icons.grid_on_rounded),
            label: Text('Navigation Grid'),
          ),
        ],
      ),
    );
  }

  Widget _buildDrawerHeader(ColorScheme colors) {
    final project = basename(_projectDir!.path);
    return Padding(
      padding: const EdgeInsets.fromLTRB(12, 20, 12, 16),
      child: Row(
        children: [
          Image.asset('images/icon.png', width: 48, height: 48),
          const SizedBox(width: 8),
          Expanded(
            child: Column(
              crossAxisAlignment: CrossAxisAlignment.start,
              children: [
                Tooltip(
                  message: project,
                  child: Text(
                    project,
                    maxLines: 1,
                    overflow: TextOverflow.ellipsis,
                    style: const TextStyle(
                      fontSize: 18,
                      fontWeight: FontWeight.w600,
                    ),
                  ),
                ),
                Text(
                  'v${widget.appVersion}',
                  style: TextStyle(
                    color: colors.onSurfaceVariant,
                    fontSize: 13,
                  ),
                ),
              ],
            ),
          ),
          const SizedBox(width: 8),
          IconButton(
            icon: const Icon(Icons.folder_open_rounded, size: 21),
            tooltip: 'Open Project',
            onPressed: _openProjectDialog,
            style: IconButton.styleFrom(
              backgroundColor: colors.surfaceContainerHigh,
              foregroundColor: colors.onSurfaceVariant,
              shape: RoundedRectangleBorder(
                borderRadius: BorderRadius.circular(9),
              ),
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildBottomButtons(ColorScheme colors) {
    final style = OutlinedButton.styleFrom(
      foregroundColor: colors.onSurface,
      side: BorderSide(color: colors.outlineVariant),
      padding: const EdgeInsets.symmetric(horizontal: 8),
    );
    return Padding(
      padding: const EdgeInsets.all(12),
      child: Row(
        children: [
          Expanded(
            child: OutlinedButton.icon(
              style: style,
              onPressed: () => launchUrl(Uri.parse('https://pathplanner.dev')),
              icon: const Icon(Icons.description_outlined, size: 18),
              label: const Text('Docs'),
            ),
          ),
          const SizedBox(width: 8),
          Expanded(
            child: OutlinedButton.icon(
              style: style,
              onPressed: () {
                Navigator.pop(this.context);
                _showSettingsDialog();
              },
              icon: const Icon(Icons.settings_outlined, size: 18),
              label: const Text('Settings'),
            ),
          ),
        ],
      ),
    );
  }

  void _handleDestinationSelected(int index) {
    setState(() {
      _selectedPage = index;
      _pageController.animateToPage(
        _selectedPage,
        duration: const Duration(milliseconds: 150),
        curve: Curves.easeInOut,
      );
    });
    Navigator.pop(this.context);
  }

  void _showSettingsDialog() {
    showDialog(
      context: this.context,
      barrierDismissible: true, // Allow dismissing by tapping outside
      builder: (BuildContext context) {
        return Theme(
          data: Theme.of(context), // Use the current theme
          child: SettingsDialog(
            prefs: widget.prefs,
            onTeamColorChanged: widget.onTeamColorChanged,
            fieldImages: _fieldImages,
            selectedField: _fieldImage ?? FieldImage.defaultField,
            onFieldSelected: (FieldImage image) {
              setState(() {
                _fieldImage = image;
                if (!_fieldImages.contains(image)) {
                  _fieldImages.add(image);
                }
                widget.prefs.setString(PrefsKeys.fieldImage, image.name);
              });
            },
            onSettingsChanged: _onProjectSettingsChanged,
          ),
        );
      },
    ).then((_) {
      // Ensure the app rebuilds correctly after dialog is closed
      setState(() {});
    });
  }

  Widget _buildBody(BuildContext context) {
    if (_projectDir != null) {
      return Stack(
        children: [
          Center(
            child: PageView(
              controller: _pageController,
              physics: const NeverScrollableScrollPhysics(),
              children: [
                ProjectPage(
                  key: ValueKey(_projectDir!.path.hashCode),
                  prefs: widget.prefs,
                  fieldImage: _fieldImage ?? FieldImage.defaultField,
                  pathplannerDirectory: _pathplannerDir,
                  fs: fs,
                  undoStack: widget.undoStack,
                  onFoldersChanged: () =>
                      _saveProjectSettingsToFile(_projectDir!),
                ),
                TelemetryPage(
                  fieldImage: _fieldImage ?? FieldImage.defaultField,
                  telemetry: widget.telemetry,
                  prefs: widget.prefs,
                ),
                NavGridPage(
                  deployDirectory: _pathplannerDir,
                  fs: fs,
                  fieldImage: _fieldImage ?? FieldImage.defaultField,
                ),
              ],
            ),
          ),
          Align(
            alignment: FractionalOffset.bottomCenter,
            child: Padding(
              padding: const EdgeInsets.all(8.0),
              child: Column(
                mainAxisSize: MainAxisSize.min,
                crossAxisAlignment: CrossAxisAlignment.start,
                children: [
                  UpdateCard(
                    currentVersion: widget.appVersion,
                    updateChecker: widget.updateChecker,
                  ),
                  PPLibUpdateCard(
                    projectDir: _projectDir!,
                    fs: widget.fs,
                    updateChecker: widget.updateChecker,
                  ),
                ],
              ),
            ),
          ),
        ],
      );
    } else {
      return Container();
    }
  }

  void _onProjectSettingsChanged() {
    ProjectPage.settingsUpdated = true;
    _saveProjectSettingsToFile(_projectDir!);

    bool useSim =
        widget.prefs.getBool(PrefsKeys.telemetryUseSim) ??
        Defaults.telemetryUseSim;
    if (!useSim) {
      String serverAddress =
          widget.prefs.getString(PrefsKeys.ntServerAddress) ??
          Defaults.ntServerAddress;

      if (serverAddress != widget.telemetry.getServerAddress()) {
        widget.telemetry.setServerAddress(serverAddress);
      }
    }
  }

  Future<void> _loadProjectSettingsFromFile(Directory projectDir) async {
    File settingsFile = fs.file(join(_pathplannerDir.path, _settingsDir));

    var json = <String, dynamic>{};

    // Keep project file access off the UI thread.
    // ignore: avoid_slow_async_io
    if (await settingsFile.exists()) {
      try {
        final fileContents = await settingsFile.readAsString();
        json = jsonDecode(fileContents);
      } catch (err, stack) {
        Log.error(
          'An error occurred while loading project settings',
          err,
          stack,
        );
      }
    }

    _setPrefDoubleFromJSON(json, PrefsKeys.robotWidth, Defaults.robotWidth);
    _setPrefDoubleFromJSON(json, PrefsKeys.robotLength, Defaults.robotLength);
    // The current app is swerve-only. Keep writing this legacy key because the
    // robot-side GUI settings loaders still require it.
    widget.prefs.setBool(PrefsKeys.holonomicMode, true);
    widget.prefs.setStringList(
      PrefsKeys.pathFolders,
      (json[PrefsKeys.pathFolders] as List<dynamic>?)
              ?.map((e) => e as String)
              .toList() ??
          Defaults.pathFolders,
    );
    widget.prefs.setStringList(
      PrefsKeys.autoFolders,
      (json[PrefsKeys.autoFolders] as List<dynamic>?)
              ?.map((e) => e as String)
              .toList() ??
          Defaults.autoFolders,
    );
    _setPrefDoubleFromJSON(
      json,
      PrefsKeys.defaultMaxVel,
      Defaults.defaultMaxVel,
    );
    _setPrefDoubleFromJSON(
      json,
      PrefsKeys.defaultMaxAngVel,
      Defaults.defaultMaxAngVel,
    );
    _setPrefDoubleFromJSON(
      json,
      PrefsKeys.defaultMaxAngAccel,
      Defaults.defaultMaxAngAccel,
    );
    _setPrefDoubleFromJSON(json, PrefsKeys.robotMass, Defaults.robotMass);
    _setPrefDoubleFromJSON(json, PrefsKeys.robotMOI, Defaults.robotMOI);
    _setPrefDoubleFromJSON(
      json,
      PrefsKeys.robotTrackwidth,
      Defaults.robotTrackwidth,
    );
    _setPrefDoubleFromJSON(
      json,
      PrefsKeys.driveWheelRadius,
      Defaults.driveWheelRadius,
    );
    _setPrefDoubleFromJSON(json, PrefsKeys.driveGearing, Defaults.driveGearing);
    _setPrefDoubleFromJSON(
      json,
      PrefsKeys.frictionTorqueCurrent,
      Defaults.frictionTorqueCurrent,
    );
    widget.prefs.setString(
      PrefsKeys.driveMotor,
      json[PrefsKeys.driveMotor] ?? Defaults.driveMotor,
    );
    _setPrefDoubleFromJSON(
      json,
      PrefsKeys.driveCurrentLimit,
      Defaults.driveCurrentLimit,
    );
    _setPrefDoubleFromJSON(json, PrefsKeys.wheelCOF, Defaults.wheelCOF);
    _setPrefDoubleFromJSON(json, PrefsKeys.flModuleX, Defaults.flModuleX);
    _setPrefDoubleFromJSON(json, PrefsKeys.flModuleY, Defaults.flModuleY);
    _setPrefDoubleFromJSON(json, PrefsKeys.frModuleX, Defaults.frModuleX);
    _setPrefDoubleFromJSON(json, PrefsKeys.frModuleY, Defaults.frModuleY);
    _setPrefDoubleFromJSON(json, PrefsKeys.blModuleX, Defaults.blModuleX);
    _setPrefDoubleFromJSON(json, PrefsKeys.blModuleY, Defaults.blModuleY);
    _setPrefDoubleFromJSON(json, PrefsKeys.brModuleX, Defaults.brModuleX);
    _setPrefDoubleFromJSON(json, PrefsKeys.brModuleY, Defaults.brModuleY);
    _setPrefDoubleFromJSON(
      json,
      PrefsKeys.bumperOffsetX,
      Defaults.bumperOffsetX,
    );
    _setPrefDoubleFromJSON(
      json,
      PrefsKeys.bumperOffsetY,
      Defaults.bumperOffsetY,
    );
    widget.prefs.setStringList(
      PrefsKeys.robotFeatures,
      (json[PrefsKeys.robotFeatures] as List?)
              ?.map((e) => e as String)
              .toList() ??
          Defaults.robotFeatures,
    );
  }

  void _setPrefDoubleFromJSON(
    Map<String, dynamic> json,
    String prefsKey,
    double defaultValue,
  ) {
    widget.prefs.setDouble(
      prefsKey,
      json[prefsKey]?.toDouble() ?? defaultValue,
    );
  }

  void _saveProjectSettingsToFile(Directory projectDir) {
    File settingsFile = fs.file(join(_pathplannerDir.path, _settingsDir));

    if (!settingsFile.existsSync()) {
      settingsFile.createSync(recursive: true);
    }

    const JsonEncoder encoder = JsonEncoder.withIndent('  ');

    Map<String, dynamic> settings = {
      PrefsKeys.robotWidth:
          widget.prefs.getDouble(PrefsKeys.robotWidth) ?? Defaults.robotWidth,
      PrefsKeys.robotLength:
          widget.prefs.getDouble(PrefsKeys.robotLength) ?? Defaults.robotLength,
      PrefsKeys.holonomicMode: true,
      PrefsKeys.pathFolders:
          widget.prefs.getStringList(PrefsKeys.pathFolders) ??
          Defaults.pathFolders,
      PrefsKeys.autoFolders:
          widget.prefs.getStringList(PrefsKeys.autoFolders) ??
          Defaults.autoFolders,
      PrefsKeys.defaultMaxVel:
          widget.prefs.getDouble(PrefsKeys.defaultMaxVel) ??
          Defaults.defaultMaxVel,
      PrefsKeys.defaultMaxAngVel:
          widget.prefs.getDouble(PrefsKeys.defaultMaxAngVel) ??
          Defaults.defaultMaxAngVel,
      PrefsKeys.defaultMaxAngAccel:
          widget.prefs.getDouble(PrefsKeys.defaultMaxAngAccel) ??
          Defaults.defaultMaxAngAccel,
      PrefsKeys.robotMass:
          widget.prefs.getDouble(PrefsKeys.robotMass) ?? Defaults.robotMass,
      PrefsKeys.robotMOI:
          widget.prefs.getDouble(PrefsKeys.robotMOI) ?? Defaults.robotMOI,
      PrefsKeys.robotTrackwidth:
          widget.prefs.getDouble(PrefsKeys.robotTrackwidth) ??
          Defaults.robotTrackwidth,
      PrefsKeys.driveWheelRadius:
          widget.prefs.getDouble(PrefsKeys.driveWheelRadius) ??
          Defaults.driveWheelRadius,
      PrefsKeys.driveGearing:
          widget.prefs.getDouble(PrefsKeys.driveGearing) ??
          Defaults.driveGearing,
      PrefsKeys.frictionTorqueCurrent:
          widget.prefs.getDouble(PrefsKeys.frictionTorqueCurrent) ??
          Defaults.frictionTorqueCurrent,
      PrefsKeys.driveMotor:
          widget.prefs.getString(PrefsKeys.driveMotor) ?? Defaults.driveMotor,
      PrefsKeys.driveCurrentLimit:
          widget.prefs.getDouble(PrefsKeys.driveCurrentLimit) ??
          Defaults.driveCurrentLimit,
      PrefsKeys.wheelCOF:
          widget.prefs.getDouble(PrefsKeys.wheelCOF) ?? Defaults.wheelCOF,
      PrefsKeys.flModuleX:
          widget.prefs.getDouble(PrefsKeys.flModuleX) ?? Defaults.flModuleX,
      PrefsKeys.flModuleY:
          widget.prefs.getDouble(PrefsKeys.flModuleY) ?? Defaults.flModuleY,
      PrefsKeys.frModuleX:
          widget.prefs.getDouble(PrefsKeys.frModuleX) ?? Defaults.frModuleX,
      PrefsKeys.frModuleY:
          widget.prefs.getDouble(PrefsKeys.frModuleY) ?? Defaults.frModuleY,
      PrefsKeys.blModuleX:
          widget.prefs.getDouble(PrefsKeys.blModuleX) ?? Defaults.blModuleX,
      PrefsKeys.blModuleY:
          widget.prefs.getDouble(PrefsKeys.blModuleY) ?? Defaults.blModuleY,
      PrefsKeys.brModuleX:
          widget.prefs.getDouble(PrefsKeys.brModuleX) ?? Defaults.brModuleX,
      PrefsKeys.brModuleY:
          widget.prefs.getDouble(PrefsKeys.brModuleY) ?? Defaults.brModuleY,
      PrefsKeys.bumperOffsetX:
          widget.prefs.getDouble(PrefsKeys.bumperOffsetX) ??
          Defaults.bumperOffsetX,
      PrefsKeys.bumperOffsetY:
          widget.prefs.getDouble(PrefsKeys.bumperOffsetY) ??
          Defaults.bumperOffsetY,
      PrefsKeys.robotFeatures:
          widget.prefs.getStringList(PrefsKeys.robotFeatures) ??
          Defaults.robotFeatures,
    };

    settingsFile
        .writeAsString(encoder.convert(settings))
        .then((_) {
          Log.debug('Wrote project settings to file');
        })
        .catchError((err) {
          Log.error('Error writing project settings', err);
        });
  }

  void _openProjectDialog() async {
    String initialDirectory = _projectDir?.path ?? fs.currentDirectory.path;
    String? projectFolder = await getDirectoryPath(
      confirmButtonText: 'Open Project',
      initialDirectory: initialDirectory,
    );
    if (projectFolder != null) {
      try {
        await _initFromProjectDir(projectFolder);
      } catch (e, stack) {
        Log.error('Failed to initialize from project directory', e, stack);
        // Try again
        _openProjectDialog();
      }
    }
  }

  Future<void> _initFromProjectDir(String projectDir) async {
    widget.prefs.setString(PrefsKeys.currentProjectDir, projectDir);

    // Check if WPILib project
    setState(() {
      if (fs.file(join(projectDir, 'build.gradle')).existsSync()) {
        _pathplannerDir = fs.directory(
          join(projectDir, 'src', 'main', 'deploy', 'pathplanner'),
        );
      } else {
        _pathplannerDir = fs.directory(
          join(projectDir, 'deploy', 'pathplanner'),
        );
      }
    });

    await _pathplannerDir.create(recursive: true);

    // Assure that a navgrid file is present
    File navgridFile = fs.file(join(_pathplannerDir.path, 'navgrid.json'));
    // Keep project file access off the UI thread.
    // ignore: avoid_slow_async_io
    navgridFile.exists().then((value) async {
      if (!value && mounted) {
        // Load default grid
        String fileContent = await DefaultAssetBundle.of(this.context)
            .loadString('resources/default_navgrid.json');
        fs
            .file(join(_pathplannerDir.path, 'navgrid.json'))
            .writeAsString(fileContent);
      }
    });

    // Clear event names
    if (projectDir != _projectDir?.path) {
      ProjectEventRegistry.clear();
      ProjectConditionRegistry.clear();
    }

    setState(() {
      _projectDir = fs.directory(projectDir);
    });

    await _loadProjectSettingsFromFile(_projectDir!);
  }

  Future<void> _loadFieldImages() async {
    Directory appDir = fs.directory(
      (await getApplicationSupportDirectory()).path,
    );
    Directory imagesDir = fs.directory(join(appDir.path, 'custom_fields'));

    imagesDir.createSync(recursive: true);

    List<FileSystemEntity> fileEntities = imagesDir.listSync();
    for (FileSystemEntity e in fileEntities) {
      _fieldImages.add(FieldImage.custom(fs.file(e.path)));
    }
  }
}
