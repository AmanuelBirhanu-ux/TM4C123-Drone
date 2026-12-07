# Quadcopter Ground Control Station

The GCS connects to the TM4C123 through USB serial using Web Serial at 115200
baud. Open it in Chrome or Edge from `http://localhost` or HTTPS, connect the
board, and select its USB serial port.

On Windows, open PowerShell in the repository folder and run
`python -m http.server 8000`, then open `http://localhost:8000/gcs/` in Chrome
or Edge. Do not open `index.html` directly as a `file://` URL. Select the
TM4C123 LaunchPad's ICDI/USB serial COM port in the browser permission prompt.
Close any other program using that COM port first.

The accepted-throttle, IMU, and flight-task diagnostics require the matching
updated firmware. Build with `make -C firmware/src all` and flash
`firmware/src/gcc/LaunchPadFlightController.bin`; older telemetry formats do
not provide these fields. The TI TivaWare dependency is not included; see
`firmware/README.md`.

The Telemetry view shows the live values currently transmitted by the firmware:
roll, pitch, yaw, four motor outputs, fault/armed state, accepted throttle, IMU
health, flight-task state, cycle counter, and minimum stack headroom. The same
view provides two joystick controls; throttle returns to zero and the other
axes return to center when released. The GCS sends the firmware's 7-byte
`0xAA` control packet and validates its 31-byte `0x55` telemetry frame.

For a safe joystick-path test, remove all propellers, connect by USB, wait for
valid telemetry, and open **Telemetry**. Confirm that **USB TRANSMIT** packet
count increases and **COMMAND SENT** changes while moving the sticks. Compare
**COMMAND RECEIVED BY BOARD** with **COMMAND SENT** to verify USB receive and
firmware parsing. To request any motor output, the board must be armed, the IMU
healthy, and the left throttle stick held up; zero throttle intentionally
commands stopped motors. Compare accepted throttle, IMU state, firmware fault,
flight-task state, and four telemetry motor outputs in **USB command
diagnostics**.
`RC_TIMEOUT` means the firmware did not receive valid commands recently. Never
test with propellers installed; disconnecting from this page sends disarm
packets when the board is reported armed.

The page and firmware block arming when the IMU is unhealthy. The firmware
reports its accepted throttle and IMU health separately, even when armed state
is set, and reports whether the flight task is failing IMU reads, idling,
mixing motor outputs, running a motor check, or unable to commit motor commands
to shared state. `MIXER COMMIT VERIFIED` is emitted only after the output
values were committed; the lock-failure state holds PWM at minimum. The
firmware also detects non-finite mixer values and keeps PWM at minimum rather
than converting invalid floats to motor commands. A control-math fault
disarms and remains latched until the board is restarted; its task status
identifies whether invalid data was in PID state, control input, PID output,
or mixed output. `USB TRANSMIT` confirms only that
the browser wrote bytes to the serial port; compare the board's accepted
throttle and motor outputs to verify that commands were received and applied.

The current firmware does not transmit battery voltage, altitude, GPS position,
or mission data and does not implement waypoint upload or autonomous mission
execution. These values and flight capabilities are intentionally not
simulated. The Mission view is a local-only planner: it can save a route in
browser storage or export it as JSON, but it does not send the route to the
controller.
