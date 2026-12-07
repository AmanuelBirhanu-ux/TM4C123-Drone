import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';

import 'package:drone_controller/main.dart';

void main() {
  testWidgets('controller screen loads', (tester) async {
    await tester.pumpWidget(const DroneControllerApp());
    expect(find.text('TM4C123'), findsOneWidget);
    expect(find.text('ARM VEHICLE'), findsOneWidget);
    expect(find.text('LEFT CONTROL'), findsOneWidget);
    expect(find.text('FLIGHT INSTRUMENTS'), findsOneWidget);
    expect(find.text('RIGHT CONTROL'), findsOneWidget);
    expect(find.text('THROTTLE / YAW'), findsOneWidget);
    expect(find.text('PITCH / ROLL'), findsOneWidget);
    expect(find.text('ATTITUDE'), findsOneWidget);
    expect(find.byType(ListView), findsNothing);
    expect(find.byTooltip('Motor channel checks'), findsOneWidget);
  });

  testWidgets('motor checks explain the available procedure and safety', (
    tester,
  ) async {
    await tester.pumpWidget(const DroneControllerApp());
    await tester.tap(find.byTooltip('Motor channel checks'));
    await tester.pumpAndSettle();

    expect(find.text('MOTOR CHANNEL CHECK'), findsOneWidget);
    expect(find.text('MOTOR 1'), findsOneWidget);
    expect(find.textContaining('not ESC endpoint calibration'), findsOneWidget);
    expect(find.text('CALIBRATE MPU6050'), findsNothing);
  });

  testWidgets('motor 4 remains reachable in a small landscape dialog', (
    tester,
  ) async {
    tester.view.physicalSize = const Size(640, 360);
    tester.view.devicePixelRatio = 1;
    addTearDown(tester.view.resetPhysicalSize);
    addTearDown(tester.view.resetDevicePixelRatio);

    await tester.pumpWidget(const DroneControllerApp());
    await tester.tap(find.byTooltip('Motor channel checks'));
    await tester.pumpAndSettle();

    final motor4 = find.text('MOTOR 4');
    await tester.ensureVisible(motor4);
    await tester.pumpAndSettle();
    expect(motor4, findsOneWidget);
    final motor4Button = find.ancestor(
      of: motor4,
      matching: find.byType(OutlinedButton),
    );
    expect(tester.getSize(motor4Button).height, greaterThanOrEqualTo(48));
  });

  testWidgets('joystick pad registers touch and drag across its full surface', (
    tester,
  ) async {
    Offset? latestValue;
    var ended = false;

    await tester.pumpWidget(
      MaterialApp(
        home: Scaffold(
          body: Center(
            child: SizedBox.square(
              dimension: 240,
              child: JoystickPad(
                value: Offset.zero,
                enabled: true,
                onChanged: (value) => latestValue = value,
                onEnd: () => ended = true,
              ),
            ),
          ),
        ),
      ),
    );

    final center = tester.getCenter(find.byType(JoystickPad));
    final gesture = await tester.startGesture(center);
    await tester.pump();
    expect(latestValue, isNotNull);

    await gesture.moveTo(center + const Offset(0, -80));
    await tester.pump();
    expect(latestValue!.dy, lessThan(0));

    await gesture.up();
    await tester.pump();
    expect(ended, isTrue);
  });
}
