import 'package:file_selector_platform_interface/file_selector_platform_interface.dart';
import 'package:material_ui/material_ui.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:pathplanner/pages/welcome_page.dart';
import 'package:pathplanner/widgets/field_image.dart';
import 'package:pathplanner/widgets/welcome_trajectory.dart';

class _ProjectPicker extends FileSelectorPlatform {
  String? folder;
  int calls = 0;

  @override
  Future<String?> getDirectoryPathWithOptions(FileDialogOptions options) async {
    calls++;
    return folder;
  }
}

void main() {
  testWidgets('welcome page', (widgetTester) async {
    await widgetTester.pumpWidget(
      const MaterialApp(
        home: Scaffold(body: WelcomePage(appVersion: '1.2.3')),
      ),
    );
    await widgetTester.pumpAndSettle();

    var versionText = find.text('v1.2.3');
    var logo = find.image(const AssetImage('images/icon.png'));
    var fieldImage = find.image(FieldImage.defaultField.image.image);
    var openButton = find.byType(ElevatedButton);

    expect(versionText, findsOneWidget);
    expect(logo, findsOneWidget);
    expect(fieldImage, findsOneWidget);
    expect(openButton, findsOneWidget);
  });

  testWidgets('the welcome animation respects reduced motion', (tester) async {
    await tester.pumpWidget(
      const MaterialApp(
        home: MediaQuery(
          data: MediaQueryData(disableAnimations: true),
          child: WelcomePage(appVersion: '1.2.3'),
        ),
      ),
    );

    final route = tester.widget<WelcomeTrajectory>(
      find.byType(WelcomeTrajectory),
    );
    expect(route.progress.isCompleted, isTrue);
    expect(find.text('Open Robot Project').hitTestable(), findsOneWidget);
  });

  testWidgets('can cancel and open a project mid-animation at minimum size', (
    tester,
  ) async {
    tester.view.devicePixelRatio = 1;
    tester.view.physicalSize = const Size(640, 360);
    addTearDown(tester.view.resetDevicePixelRatio);
    addTearDown(tester.view.resetPhysicalSize);
    final original = FileSelectorPlatform.instance;
    final picker = _ProjectPicker();
    FileSelectorPlatform.instance = picker;
    addTearDown(() => FileSelectorPlatform.instance = original);

    final navigator = GlobalKey<NavigatorState>();
    await tester.pumpWidget(
      MaterialApp(navigatorKey: navigator, home: const SizedBox()),
    );
    final selected = navigator.currentState!.push<String>(
      PageRouteBuilder(
        transitionDuration: Duration.zero,
        pageBuilder: (_, _, _) => const WelcomePage(appVersion: '1.2.3'),
      ),
    );
    await tester.pump();
    final button = find.text('Open Robot Project');
    await tester.tap(button);
    await tester.pump(const Duration(milliseconds: 1700));
    expect(picker.calls, 1);
    final route = tester.widget<WelcomeTrajectory>(
      find.byType(WelcomeTrajectory),
    );
    expect(route.progress.value, inExclusiveRange(0, 1));

    picker.folder = '/robot';
    await tester.tap(button);
    await tester.pumpAndSettle();
    expect(await selected, '/robot');
    expect(find.byType(WelcomePage), findsNothing);
  });
}
