import 'package:material_ui/material_ui.dart';

ThemeData pathPlannerTheme(Color teamColor) {
  final colors = ColorScheme.fromSeed(
    seedColor: teamColor,
    brightness: Brightness.dark,
  );
  final edge = BorderSide(color: colors.outlineVariant.withAlpha(165));
  final menuShape = RoundedRectangleBorder(
    borderRadius: BorderRadius.circular(12),
    side: edge,
  );
  final controlShape = RoundedRectangleBorder(
    borderRadius: BorderRadius.circular(9),
  );

  final inputBorder = OutlineInputBorder(
    borderRadius: BorderRadius.circular(8),
    borderSide: BorderSide(color: colors.outlineVariant),
  );

  return ThemeData(
    useMaterial3: true,
    colorScheme: colors,
    appBarTheme: AppBarThemeData(
      backgroundColor: colors.surfaceContainerLow,
      surfaceTintColor: Colors.transparent,
      shape: Border(bottom: edge),
    ),
    inputDecorationTheme: InputDecorationThemeData(
      filled: true,
      fillColor: colors.surface.withAlpha(180),
      border: inputBorder,
      enabledBorder: inputBorder,
      disabledBorder: inputBorder.copyWith(
        borderSide: BorderSide(color: colors.outlineVariant.withAlpha(120)),
      ),
      focusedBorder: inputBorder.copyWith(
        borderSide: BorderSide(color: colors.primary, width: 1.5),
      ),
      floatingLabelStyle: WidgetStateTextStyle.resolveWith(
        (states) => TextStyle(
          fontSize: 14,
          fontWeight: FontWeight.w500,
          color: states.contains(WidgetState.disabled)
              ? colors.onSurface.withAlpha(155)
              : null,
        ),
      ),
    ),
    textButtonTheme: TextButtonThemeData(
      style: TextButton.styleFrom(shape: controlShape),
    ),
    filledButtonTheme: FilledButtonThemeData(
      style: FilledButton.styleFrom(shape: controlShape),
    ),
    elevatedButtonTheme: ElevatedButtonThemeData(
      style: ElevatedButton.styleFrom(shape: controlShape),
    ),
    outlinedButtonTheme: OutlinedButtonThemeData(
      style: OutlinedButton.styleFrom(shape: controlShape),
    ),
    segmentedButtonTheme: SegmentedButtonThemeData(
      style: SegmentedButton.styleFrom(
        shape: controlShape,
        side: BorderSide(color: colors.outlineVariant),
        selectedBackgroundColor: colors.primaryContainer,
        selectedForegroundColor: colors.onPrimaryContainer,
      ),
    ),
    tabBarTheme: TabBarThemeData(
      dividerColor: edge.color,
      labelColor: colors.primary,
      unselectedLabelColor: colors.onSurfaceVariant,
      labelStyle: const TextStyle(fontSize: 15, fontWeight: FontWeight.w600),
      unselectedLabelStyle: const TextStyle(
        fontSize: 15,
        fontWeight: FontWeight.w500,
      ),
      splashBorderRadius: BorderRadius.circular(8),
    ),
    popupMenuTheme: PopupMenuThemeData(
      shape: menuShape,
      color: colors.surfaceContainerHigh,
      surfaceTintColor: Colors.transparent,
      menuPadding: const EdgeInsets.symmetric(vertical: 4),
      elevation: 6,
    ),
    menuTheme: MenuThemeData(
      style: MenuStyle(
        shape: WidgetStatePropertyAll(menuShape),
        backgroundColor: WidgetStatePropertyAll(colors.surfaceContainerHigh),
      ),
    ),
    dialogTheme: DialogThemeData(
      backgroundColor: colors.surfaceContainerLow,
      surfaceTintColor: Colors.transparent,
      barrierColor: colors.scrim.withAlpha(155),
      titleTextStyle: TextStyle(
        color: colors.onSurface,
        fontSize: 20,
        fontWeight: FontWeight.w600,
      ),
      contentTextStyle: TextStyle(
        color: colors.onSurfaceVariant,
        fontSize: 14,
        height: 1.45,
      ),
      actionsPadding: const EdgeInsets.fromLTRB(20, 0, 20, 16),
      insetPadding: const EdgeInsets.symmetric(horizontal: 24, vertical: 16),
      shape: RoundedRectangleBorder(
        borderRadius: BorderRadius.circular(16),
        side: edge,
      ),
    ),
    snackBarTheme: SnackBarThemeData(
      behavior: SnackBarBehavior.floating,
      backgroundColor: colors.surfaceContainerHighest,
      contentTextStyle: TextStyle(color: colors.onSurface, fontSize: 14),
      actionTextColor: colors.primary,
      shape: menuShape,
    ),
    tooltipTheme: TooltipThemeData(
      textStyle: TextStyle(color: colors.onSurface, fontSize: 13),
      padding: const EdgeInsets.symmetric(horizontal: 10, vertical: 6),
      decoration: BoxDecoration(
        color: colors.surfaceContainerHighest,
        border: Border.fromBorderSide(BorderSide(color: colors.outlineVariant)),
        borderRadius: BorderRadius.circular(7),
      ),
    ),
  );
}
