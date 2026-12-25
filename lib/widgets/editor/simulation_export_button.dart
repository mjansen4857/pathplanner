import 'package:material_ui/material_ui.dart';
import 'package:pathplanner/path/simulation/simulation_state.dart';
import 'package:pathplanner/widgets/dialogs/simulation_export_dialog.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:shared_preferences/shared_preferences.dart';

class SimulationExportButton extends StatelessWidget {
  final String name;
  final FieldImage fieldImage;
  final List<PathSimulationResult> routes;
  final SharedPreferences prefs;
  final bool isSimulating;
  final bool needsPreviewSelection;

  const SimulationExportButton({
    super.key,
    required this.name,
    required this.fieldImage,
    required this.routes,
    required this.prefs,
    required this.isSimulating,
    this.needsPreviewSelection = false,
  });

  @override
  Widget build(BuildContext context) {
    String? unavailableReason;
    if (needsPreviewSelection) {
      unavailableReason = 'Select the eye on a Start card to preview a route';
    } else if (isSimulating) {
      unavailableReason = 'Waiting for the simulation to finish';
    } else if (routes.isEmpty) {
      unavailableReason = 'No simulated routes to export';
    }

    return IconButton(
      key: const ValueKey('exportSimulationButton'),
      tooltip: unavailableReason ?? 'Export Image',
      icon: const Icon(Icons.save_alt_rounded),
      onPressed: unavailableReason != null
          ? null
          : () => showSimulationExportDialog(
              context,
              name: name,
              fieldImage: fieldImage,
              routes: routes,
              prefs: prefs,
            ),
    );
  }
}
