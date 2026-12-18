import 'package:material_ui/material_ui.dart';

/// Routes are numbered in simulation traversal order in both editors.
Color previewRouteColor(ColorScheme scheme, int routeIndex) {
  if (routeIndex == 0) return scheme.primary;
  // Space route hues by the golden angle, starting at the theme's primary hue.
  final primaryHue = HSLColor.fromColor(scheme.primary).hue;
  final hue = (primaryHue + routeIndex * 137.508) % 360;
  return HSLColor.fromAHSL(
    1,
    hue,
    0.8,
    scheme.brightness == Brightness.dark ? 0.68 : 0.35,
  ).toColor();
}
