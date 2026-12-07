# Python Motor + IMU Engineering Lab

This is the local Python replacement for the browser-based MATLAB USB workflow.
It must run on the Windows computer physically connected to the TM4C123 board.
It includes the DC motor simulation, noisy six-axis IMU model, complementary
filter, live plots, a rotating 3D motor view, parameter controls, CSV/JSON
logging, automatic COM-port discovery, telemetry parsing, and 20 Hz joystick
control packets.

The application does not send ARM or DISARM commands. The board owns the arm
state; the Python status panel reads `fault == 1` as `BOARD ARMED`. `STOP USB
CONTROL` stops Python packets and does not change the board arm state.

## Install and run on Windows

```powershell
cd python_motor_imu_sim
python -m pip install -r requirements.txt
python drone_lab.py --list-ports
python drone_lab.py
```

Connect the TM4C123 board, choose its COM port, click **Connect USB**, then
click **Start USB control**. The board telemetry should show its arm state and
attitude. Test with propellers removed.

The program can also run entirely as a simulator without a board. `--port
COM4` preselects a known port. The firmware uses 115200 baud, the `0xAA`
control packet, and the `0x55 ... 0x66` telemetry packet described in the
source comments.

## Hardware commands and firmware health

```powershell
C:\Python314\python.exe drone_lab.py --list-ports
C:\Python314\python.exe drone_lab.py --port COM4
```

The USB panel reports: `0 DISARMED/OK`, `1 ARMED OK`, `2 PIR MOTION`, `3 LOW
BATTERY`, `4 RC TIMEOUT`, and `5 IMU FAILURE`. It also reports real M1-M4 PWM
telemetry and TX/RX counters.

The **PID Nyquist** window marks `-1 + 0j`, shows the closed-loop step response,
and reports approximate Nyquist distance, phase margin, and gain margin. These
are tuning diagnostics; remove propellers during bench testing.
