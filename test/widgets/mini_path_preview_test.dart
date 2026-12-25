import 'package:material_ui/material_ui.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/util/wpimath/geometry.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:pathplanner/widgets/mini_path_preview.dart';

void main() {
  const paths = [
    [Translation2d(1, 2), Translation2d(3, 4)],
    [Translation2d(3, 4), Translation2d(2, 5)],
  ];

  testWidgets('mini preview w/ small image', (widgetTester) async {
    var fieldImage = FieldImage.official(OfficialField.chargedUp);

    await widgetTester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: MiniPathsPreview(paths: paths, fieldImage: fieldImage),
        ),
      ),
    );

    expect(find.byType(PathPreviewPainter), findsOneWidget);
    expect(find.image(fieldImage.image.image), findsOneWidget);
  });

  testWidgets('mini preview w/o small image', (widgetTester) async {
    var fieldImage = FieldImage.official(OfficialField.rapidReact);

    await widgetTester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: MiniPathsPreview(paths: paths, fieldImage: fieldImage),
        ),
      ),
    );

    expect(find.byType(PathPreviewPainter), findsOneWidget);
    expect(find.image(fieldImage.image.image), findsOneWidget);
  });
}
