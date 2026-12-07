# TM4C123 Flutter flight controller

> **Flight validation incomplete:** This project is under development and has
> not completed comprehensive flight validation. Passing software or bench
> checks does not establish that the aircraft is safe to fly. Do not rely on
> this project alone for flight safety; keep propellers removed during bench
> testing and complete a documented, independent safety review before flight.

Android controller for the HC-05/HC-06 Bluetooth Classic module. It provides
live board status, telemetry, four-axis joystick control, and explicit
firmware-confirmed ARM/DISARM commands and a short, capped check of an
individual motor output.

The controller locks to landscape orientation. Its fixed dashboard keeps the
attitude indicator and connection/arming status alongside centered joystick
controls without a vertically scrolling page. The horizon uses real roll and
pitch telemetry; the current firmware does not provide altitude/GPS telemetry,
so no altitude value is fabricated.

## Run

1. Pair the HC-05/HC-06 in Android Bluetooth settings.
2. Connect its TXD to the board's Bluetooth UART RX, its RXD to UART TX, and
   connect grounds. In the current firmware, Bluetooth uses UART5 on PE4
   (RX) and PE5 (TX); verify your board wiring and voltage levels before use.
3. From this directory, run:

```powershell
flutter pub get
flutter run
```

Select the paired module in the app. It sends a 7-byte packet every 50 ms at
9600 baud:

```text
AA type throttle pitch roll yaw checksum
```

The checksum is the XOR of `type`, `throttle`, `pitch`, `roll`, and `yaw`.
Packet types are `0x00` for controls, `0x01` for ARM, and `0x02` for DISARM.
The app only displays the armed state after a valid telemetry frame confirms
the board's state. Arming is enabled only while recent telemetry is arriving.
Telemetry frames also report the throttle accepted by the firmware and the
MPU6050 health state. Arming is blocked when the board reports an unhealthy
IMU; the firmware enforces the same calibration and sensor checks.
The controller also displays flight-task state, cycle count, and minimum stack
headroom. This 31-byte telemetry format requires matching updated firmware;
older telemetry formats are not parsed.

Open the build-circle action for motor channel checks. Checks exercise one
output at a time at a fixed low command for at most
1.5 seconds and require a fresh telemetry link and a disarmed, zero-throttle
state. Remove all propellers before any motor check and keep clear of the
motors. These checks do not calibrate ESC throttle endpoints; follow the ESC
manufacturer's procedure manually with propellers removed.

The motor check command uses packet type `0x04`; the throttle byte selects
channel 1–4. Firmware replies with a six-byte
`[0x56, command, status, detail, checksum, 0x66]` status frame over USB and
Bluetooth. Status is `0` started, `1` succeeded, `2` failed, or `3` rejected.
Older firmware does not support this command.

The left joystick controls throttle/yaw; the right joystick controls
pitch/roll. Releasing either stick returns its axes to safe neutral values.
Remove propellers before bench testing. HC-05/HC-06 Bluetooth Classic is
Android-only; this app does not support iPhone/iPad connections to these
modules.

## Related project tools

- [Firmware source and build requirements](firmware/README.md)
- [Browser ground-control station and HTML diagnostics](gcs/README.md)
- [Python motor/IMU simulator and USB utility](python_motor_imu_sim/README.md)

The public repository omits TI TivaWare source because its license restricts
redistribution. See the firmware README for the local build dependency.

## Checks

Run the Flutter tests from the repository root with `flutter test`. Check the
Python utility syntax with `python -m py_compile
python_motor_imu_sim/drone_lab.py`.
