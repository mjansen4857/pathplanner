import 'package:material_ui/material_ui.dart';

class InfoCard extends StatelessWidget {
  final String value;

  const InfoCard({super.key, required this.value});

  @override
  Widget build(BuildContext context) {
    final colors = Theme.of(context).colorScheme;
    return Container(
      padding: const EdgeInsets.symmetric(horizontal: 8, vertical: 4),
      decoration: BoxDecoration(
        color: colors.surface.withAlpha(155),
        borderRadius: BorderRadius.circular(6),
      ),
      child: FittedBox(
        fit: BoxFit.scaleDown,
        child: Text(
          value,
          style: TextStyle(
            fontWeight: FontWeight.w500,
            fontFeatures: const [FontFeature.tabularFigures()],
            color: colors.onSurfaceVariant,
            fontSize: 13,
          ),
        ),
      ),
    );
  }
}
