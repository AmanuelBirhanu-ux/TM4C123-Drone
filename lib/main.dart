import 'dart:async';
import 'dart:typed_data';

import 'package:flutter/material.dart';
import 'package:flutter/services.dart';
import 'package:flutter_bluetooth_serial/flutter_bluetooth_serial.dart';

Future<void> main() async {
  WidgetsFlutterBinding.ensureInitialized();
  await SystemChrome.setPreferredOrientations(const [
    DeviceOrientation.landscapeLeft,
    DeviceOrientation.landscapeRight,
  ]);
  runApp(const DroneControllerApp());
}

class DroneControllerApp extends StatelessWidget {
  const DroneControllerApp({super.key});

  @override
  Widget build(BuildContext context) {
    return MaterialApp(
      debugShowCheckedModeBanner: false,
      title: 'TM4C123 Drone Controller',
      theme: ThemeData.dark(useMaterial3: true).copyWith(
        colorScheme: ColorScheme.fromSeed(
          seedColor: Colors.cyan,
          brightness: Brightness.dark,
        ),
      ),
      home: const DroneControllerPage(),
    );
  }
}

class DroneControllerPage extends StatefulWidget {
  const DroneControllerPage({super.key});

  @override
  State<DroneControllerPage> createState() => _DroneControllerPageState();
}

class _DroneControllerPageState extends State<DroneControllerPage> {
  BluetoothConnection? _connection;
  StreamSubscription<Uint8List>? _inputSubscription;
  List<BluetoothDevice> _bondedDevices = const [];
  Timer? _packetTimer;
  Timer? _uiTimer;
  Timer? _maintenanceTimer;
  Future<void> _sendChain = Future<void>.value();
  Uint8List _rxBuffer = Uint8List(0);
  Offset _leftStick = Offset.zero;
  Offset _rightStick = Offset.zero;
  bool _firmwareArmed = false;
  bool _imuHealthy = false;
  bool _hasTelemetry = false;
  bool _commandInProgress = false;
  int _txPackets = 0;
  int _txBytes = 0;
  int _rxBytes = 0;
  int _telemetryFrames = 0;
  int _faultCode = 0;
  int? _acceptedThrottle;
  int? _flightStatus;
  int _flightCycles = 0;
  int _flightStackHighWater = 0;
  String _fault = 'NONE';
  String _motorOutputs = '0,0,0,0';
  DateTime? _lastRx;
  String _lastPacket = '-';
  String _lastError = '-';
  String _status = 'Disconnected';
  String _maintenanceStatus = 'Idle';
  String _selectedName = 'No device selected';
  int? _activeMaintenanceCommand;
  bool _maintenanceBusy = false;
  bool? _pendingArmState;
  DateTime? _armRequestAt;

  @override
  void initState() {
    super.initState();
    _packetTimer = Timer.periodic(const Duration(milliseconds: 50), (_) {
      if (!_commandInProgress) unawaited(_sendControlPacket());
    });
    _uiTimer = Timer.periodic(const Duration(milliseconds: 250), (_) {
      if (!mounted) return;
      final requestTimedOut =
          _pendingArmState != null &&
          _armRequestAt != null &&
          DateTime.now().difference(_armRequestAt!) >
              const Duration(seconds: 2);
      if (requestTimedOut) {
        setState(() {
          _pendingArmState = null;
          _armRequestAt = null;
          _status = 'Command not confirmed · $_fault';
        });
      } else if (_connection?.isConnected ?? false) {
        setState(() {
          if (!_hasFreshTelemetry) _status = 'Telemetry stale · awaiting board';
        });
      }
    });
  }

  @override
  void dispose() {
    _packetTimer?.cancel();
    _uiTimer?.cancel();
    _maintenanceTimer?.cancel();
    _inputSubscription?.cancel();
    _connection?.dispose();
    super.dispose();
  }

  Future<void> _refreshDevices() async {
    try {
      final devices = await FlutterBluetoothSerial.instance.getBondedDevices();
      if (mounted) setState(() => _bondedDevices = devices);
    } catch (error) {
      if (mounted) _showMessage('Bluetooth permission error: $error');
    }
  }

  Future<void> _chooseDevice() async {
    await _refreshDevices();
    if (!mounted) return;
    final device = await showModalBottomSheet<BluetoothDevice>(
      context: context,
      showDragHandle: true,
      builder: (context) => SafeArea(
        child: ListView(
          shrinkWrap: true,
          children: [
            const ListTile(
              title: Text('Paired Bluetooth devices'),
              subtitle: Text(
                'Pair the HC-05 in Android Bluetooth settings first.',
              ),
            ),
            ..._bondedDevices.map(
              (device) => ListTile(
                leading: const Icon(Icons.bluetooth),
                title: Text(device.name ?? 'Unnamed device'),
                subtitle: Text(device.address),
                onTap: () => Navigator.pop(context, device),
              ),
            ),
            if (_bondedDevices.isEmpty)
              const ListTile(
                title: Text('No paired devices found'),
                subtitle: Text('Pair the HC-05 and tap refresh.'),
              ),
          ],
        ),
      ),
    );
    if (device != null) await _connect(device);
  }

  Future<void> _connect(BluetoothDevice device) async {
    await _disconnect();
    setState(() {
      _selectedName = device.name ?? device.address;
      _status = 'Connecting...';
    });
    try {
      final connection = await BluetoothConnection.toAddress(device.address);
      _connection = connection;
      _rxBuffer = Uint8List(0);
      _inputSubscription = connection.input?.listen(
        (data) => _consumeTelemetry(Uint8List.fromList(data)),
        onError: (error) => _setConnectionError('Receive error: $error'),
        onDone: _handleConnectionClosed,
        cancelOnError: false,
      );
      if (mounted) setState(() => _status = 'Connected');
      // Send an immediate valid packet so the firmware can detect the SPP link
      // and play the Bluetooth-connected beep before the timer starts.
      await _sendControlPacket();
      _showMessage('Connected to $_selectedName');
    } catch (error) {
      if (mounted) setState(() => _status = 'Connection failed');
      _showMessage('Could not connect: $error');
    }
  }

  Future<void> _disconnect() async {
    final connection = _connection;
    if (connection?.isConnected ?? false) {
      _commandInProgress = true;
      try {
        await _sendControlPacket(type: 0x02);
        await Future<void>.delayed(const Duration(milliseconds: 50));
        await _sendControlPacket(type: 0x02);
      } catch (error) {
        _lastError = 'Disarm on disconnect failed: $error';
      }
    }
    await _inputSubscription?.cancel();
    _inputSubscription = null;
    await _connection?.finish();
    _connection = null;
    if (mounted) {
      setState(() {
        _firmwareArmed = false;
        _imuHealthy = false;
        _acceptedThrottle = null;
        _flightStatus = null;
        _flightCycles = 0;
        _flightStackHighWater = 0;
        _hasTelemetry = false;
        _pendingArmState = null;
        _armRequestAt = null;
        _maintenanceBusy = false;
        _activeMaintenanceCommand = null;
        _maintenanceTimer?.cancel();
        _commandInProgress = false;
        _status = 'Disconnected';
      });
    }
  }

  Future<bool> _sendControlPacket({
    int type = 0x00,
    int? throttleOverride,
    int? pitchOverride,
    int? rollOverride,
    int? yawOverride,
  }) {
    final operation = _sendChain.then((_) async {
      final connection = _connection;
      if (connection == null || !connection.isConnected) return false;

      // The board treats throttle 0 as the safe idle command. Keep the
      // joystick center and release position at zero; only upward movement
      // produces throttle. This prevents a centered stick from sending 50%.
      final throttle =
          throttleOverride ??
          ((-_leftStick.dy).clamp(0.0, 1.0) * 255).round().clamp(0, 255);
      final yaw =
          yawOverride ?? ((_leftStick.dx * 127) + 127).round().clamp(0, 255);
      final pitch =
          pitchOverride ??
          ((-_rightStick.dy * 127) + 127).round().clamp(0, 255);
      final roll =
          rollOverride ?? ((_rightStick.dx * 127) + 127).round().clamp(0, 255);
      final checksum = type ^ throttle ^ pitch ^ roll ^ yaw;
      final packet = Uint8List.fromList([
        0xAA,
        type,
        throttle,
        pitch,
        roll,
        yaw,
        checksum,
      ]);
      try {
        connection.output.add(packet);
        // flutter_bluetooth_serial already serializes output.add() calls.
        // Waiting for allSent on every 50 ms heartbeat can leave the control
        // chain blocked behind the plugin's queue, causing the firmware's
        // 500 ms RC timeout to disarm the vehicle. Critical packets still wait
        // for the queue so ARM/DISARM and maintenance commands remain ordered.
        if (type != 0x00) {
          await connection.output.allSent;
        }
        if (mounted) {
          setState(() {
            _txPackets++;
            _txBytes += packet.length;
            _lastPacket = packet
                .map((b) => b.toRadixString(16).padLeft(2, '0'))
                .join(' ');
            _lastError = '-';
          });
        }
        return true;
      } catch (error) {
        _setConnectionError('Send error: $error');
        return false;
      }
    });
    _sendChain = operation.then<void>((_) {});
    return operation;
  }

  bool get _hasFreshTelemetry =>
      _hasTelemetry &&
      _lastRx != null &&
      DateTime.now().difference(_lastRx!) < const Duration(milliseconds: 750);

  Future<void> _toggleArmed() async {
    final connection = _connection;
    if (connection == null || !connection.isConnected || _maintenanceBusy) {
      return;
    }
    if (!_hasFreshTelemetry) {
      _showMessage(
        'Waiting for fresh board telemetry before sending an arm command.',
      );
      return;
    }
    if (_commandInProgress) return;

    final arm = !_firmwareArmed;
    if (arm) {
      if (!_imuHealthy) {
        _showMessage(
          'Arming blocked: the board reports an unhealthy MPU6050. Check the sensor and restart calibration.',
        );
        return;
      }
      final confirmed = await showDialog<bool>(
        context: context,
        builder: (context) => AlertDialog(
          title: const Text('Arm flight controller?'),
          content: const Text(
            'Confirm the area is clear and the controller is ready. For bench testing, remove all propellers before arming.',
          ),
          actions: [
            TextButton(
              onPressed: () => Navigator.pop(context, false),
              child: const Text('CANCEL'),
            ),
            FilledButton(
              onPressed: () => Navigator.pop(context, true),
              child: const Text('ARM'),
            ),
          ],
        ),
      );
      if (confirmed != true || !mounted) return;
      if (!_hasFreshTelemetry) {
        _showMessage(
          'Telemetry went stale. Wait for fresh board data and try again.',
        );
        return;
      }
    }

    _commandInProgress = true;
    if (arm) {
      setState(() {
        _leftStick = Offset.zero;
        _rightStick = Offset.zero;
        _pendingArmState = true;
        _armRequestAt = DateTime.now();
        _status = 'Arm request sent · waiting for board';
      });
      await _sendControlPacket(type: 0x00);
      await _sendControlPacket(type: 0x01);
    } else {
      setState(() {
        _leftStick = Offset.zero;
        _rightStick = Offset.zero;
        _pendingArmState = false;
        _armRequestAt = DateTime.now();
        _status = 'Disarm request sent · waiting for board';
      });
      await _sendControlPacket(type: 0x02);
      await Future<void>.delayed(const Duration(milliseconds: 50));
      await _sendControlPacket(type: 0x02);
    }
    if (mounted) {
      setState(() => _commandInProgress = false);
    } else {
      _commandInProgress = false;
    }
  }

  Future<void> _requestMotorCheck(int channel) async {
    if (!_canRunMaintenance()) return;
    final confirmed = await showDialog<bool>(
      context: context,
      builder: (context) => AlertDialog(
        title: Text('Check motor channel $channel?'),
        content: const Text(
          'REMOVE ALL PROPELLERS and keep clear of the motors. The board will send a fixed low output to one channel for at most 1.5 seconds. This is a channel check, not ESC endpoint calibration.',
        ),
        actions: [
          TextButton(
            onPressed: () => Navigator.pop(context, false),
            child: const Text('CANCEL'),
          ),
          FilledButton(
            style: FilledButton.styleFrom(backgroundColor: Colors.deepOrange),
            onPressed: () => Navigator.pop(context, true),
            child: const Text('PROPS REMOVED · START'),
          ),
        ],
      ),
    );
    if (confirmed == true) {
      await _startMotorCheck(channel);
    }
  }

  bool _canRunMaintenance() {
    if (!(_connection?.isConnected ?? false)) {
      _showMessage('Connect to the flight controller first.');
      return false;
    }
    if (!_hasFreshTelemetry) {
      _showMessage('Wait for fresh board telemetry before maintenance.');
      return false;
    }
    if (_firmwareArmed || _maintenanceBusy || _commandInProgress) {
      _showMessage('Maintenance requires the board to be disarmed and idle.');
      return false;
    }
    return true;
  }

  Future<void> _startMotorCheck(int channel) async {
    if (!_canRunMaintenance()) return;
    setState(() {
      _leftStick = Offset.zero;
      _rightStick = Offset.zero;
      _maintenanceBusy = true;
      _activeMaintenanceCommand = 0x04;
      _maintenanceStatus = 'Requesting motor $channel channel check…';
    });

    _commandInProgress = true;
    final sent = await _sendControlPacket(
      type: 0x04,
      throttleOverride: channel,
      pitchOverride: 127,
      rollOverride: 127,
      yawOverride: 127,
    );
    _commandInProgress = false;
    if (!sent) {
      if (mounted) {
        setState(() {
          _maintenanceBusy = false;
          _activeMaintenanceCommand = null;
          _maintenanceStatus = 'Request could not be sent.';
        });
      }
      return;
    }

    _maintenanceTimer?.cancel();
    _maintenanceTimer = Timer(const Duration(seconds: 4), () {
      if (!mounted || _activeMaintenanceCommand != 0x04) return;
      setState(() {
        _maintenanceBusy = false;
        _activeMaintenanceCommand = null;
        _maintenanceStatus = 'No completion response from the board.';
      });
    });
  }

  void _showCalibrationTools() {
    showDialog<void>(
      context: context,
      builder: (context) {
        final contentWidth = (MediaQuery.sizeOf(context).width - 80)
            .clamp(240.0, 420.0)
            .toDouble();
        return AlertDialog(
          scrollable: true,
          title: const Text('MOTOR CHANNEL CHECK'),
          content: SizedBox(
            width: contentWidth,
            child: Column(
              mainAxisSize: MainAxisSize.min,
              crossAxisAlignment: CrossAxisAlignment.stretch,
              children: [
                const Text(
                  'Run only while disarmed with fresh telemetry. This is a low-output motor/ESC channel check, not ESC endpoint calibration.',
                  style: TextStyle(color: Colors.white70, fontSize: 12),
                ),
                const SizedBox(height: 12),
                const Text(
                  'MOTOR CHANNEL CHECK · 1.5 s · LOW OUTPUT',
                  style: TextStyle(fontSize: 10, color: Colors.orangeAccent),
                ),
                const SizedBox(height: 4),
                Wrap(
                  spacing: 4,
                  runSpacing: 4,
                  children: [
                    for (var channel = 1; channel <= 4; channel++)
                      SizedBox(
                        width: (contentWidth - 4) / 2,
                        height: 48,
                        child: OutlinedButton(
                          onPressed:
                              !_maintenanceBusy &&
                                  !_firmwareArmed &&
                                  _hasFreshTelemetry
                              ? () {
                                  Navigator.pop(context);
                                  _requestMotorCheck(channel);
                                }
                              : null,
                          child: Text('MOTOR $channel'),
                        ),
                      ),
                  ],
                ),
                if (_maintenanceStatus != 'Idle') ...[
                  const SizedBox(height: 8),
                  Text(
                    _maintenanceStatus,
                    style: const TextStyle(
                      color: Colors.cyanAccent,
                      fontSize: 12,
                    ),
                  ),
                ],
              ],
            ),
          ),
          actions: [
            TextButton(
              onPressed: () => Navigator.pop(context),
              child: const Text('CLOSE'),
            ),
          ],
        );
      },
    );
  }

  void _handleConnectionClosed() {
    if (!mounted) return;
    setState(() {
      _connection = null;
      _firmwareArmed = false;
      _imuHealthy = false;
      _acceptedThrottle = null;
      _flightStatus = null;
      _flightCycles = 0;
      _flightStackHighWater = 0;
      _hasTelemetry = false;
      _pendingArmState = null;
      _armRequestAt = null;
      _maintenanceTimer?.cancel();
      _maintenanceBusy = false;
      _activeMaintenanceCommand = null;
      _commandInProgress = false;
      _status = 'Disconnected';
    });
  }

  void _setConnectionError(String message) {
    if (!mounted) return;
    setState(() {
      _lastError = message;
      _status = 'Connection error';
    });
  }

  void _consumeTelemetry(Uint8List data) {
    _rxBytes += data.length;
    final combined = Uint8List(_rxBuffer.length + data.length)
      ..setAll(0, _rxBuffer)
      ..setAll(_rxBuffer.length, data);
    _rxBuffer = combined;
    _consumeCalibrationFrames();

    while (_rxBuffer.length >= 31) {
      var start = -1;
      for (var i = 0; i <= _rxBuffer.length - 31; i++) {
        if (_rxBuffer[i] != 0x55 ||
            _rxBuffer[i + 30] != 0x66 ||
            _rxBuffer[i + 21] > 6 ||
            _rxBuffer[i + 23] > 1 ||
            _rxBuffer[i + 24] > 13) {
          continue;
        }
        var checksum = 0;
        for (var j = 1; j < 29; j++) {
          checksum ^= _rxBuffer[i + j];
        }
        if (_rxBuffer[i + 29] == checksum) {
          start = i;
          break;
        }
      }
      if (start < 0) {
        _rxBuffer = Uint8List.fromList(
          _rxBuffer.sublist(_rxBuffer.length - 30),
        );
        break;
      }
      if (start > 0) _rxBuffer = Uint8List.fromList(_rxBuffer.sublist(start));

      final frame = _rxBuffer.sublist(0, 31);
      final view = ByteData.sublistView(frame);
      final faultCode = frame[21];
      final acceptedThrottle = frame[22];
      final imuHealthy = frame[23] == 1;
      final flightStatus = frame[24];
      final flightCycles = view.getUint16(25, Endian.little);
      final flightStackHighWater = view.getUint16(27, Endian.little);
      final motors = [
        view.getUint16(13, Endian.little),
        view.getUint16(15, Endian.little),
        view.getUint16(17, Endian.little),
        view.getUint16(19, Endian.little),
      ];
      final roll = view.getFloat32(1, Endian.little);
      final pitch = view.getFloat32(5, Endian.little);
      final yaw = view.getFloat32(9, Endian.little);
      final firmwareArmed = faultCode == 1;
      if (mounted) {
        setState(() {
          _telemetryFrames++;
          _lastRx = DateTime.now();
          _faultCode = faultCode;
          _acceptedThrottle = acceptedThrottle;
          _imuHealthy = imuHealthy;
          _flightStatus = flightStatus;
          _flightCycles = flightCycles;
          _flightStackHighWater = flightStackHighWater;
          _fault = const [
            'NONE',
            'ARMED_OK',
            'PIR_MOTION',
            'LOW_BATTERY',
            'RC_TIMEOUT',
            'IMU_FAILURE',
            'CONTROL_MATH',
          ][faultCode];
          _motorOutputs = motors.join(',');
          _attitudeRoll = roll;
          _attitudePitch = pitch;
          _attitudeYaw = yaw;
          _firmwareArmed = firmwareArmed;
          _hasTelemetry = true;
          if (_pendingArmState != null && _pendingArmState == firmwareArmed) {
            _pendingArmState = null;
            _armRequestAt = null;
            _status = firmwareArmed
                ? 'Armed · confirmed by board'
                : 'Disarmed · confirmed by board';
          } else if (_pendingArmState != null &&
              _armRequestAt != null &&
              DateTime.now().difference(_armRequestAt!) >
                  const Duration(seconds: 2)) {
            _pendingArmState = null;
            _armRequestAt = null;
            _status = 'Command not confirmed · $_fault';
          } else if (_pendingArmState == null) {
            _status = firmwareArmed ? 'Armed' : 'Disarmed';
          }
        });
      }
      _rxBuffer = Uint8List.fromList(_rxBuffer.sublist(31));
    }
  }

  void _consumeCalibrationFrames() {
    while (_rxBuffer.length >= 6) {
      var frameStart = -1;
      for (var i = 0; i <= _rxBuffer.length - 6; i++) {
        final command = _rxBuffer[i + 1];
        final status = _rxBuffer[i + 2];
        if (_rxBuffer[i] == 0x56 &&
            command == 0x04 &&
            status <= 0x03 &&
            _rxBuffer[i + 4] ==
                (_rxBuffer[i + 1] ^ _rxBuffer[i + 2] ^ _rxBuffer[i + 3]) &&
            _rxBuffer[i + 5] == 0x66) {
          frameStart = i;
          break;
        }
      }
      if (frameStart < 0) return;
      if (frameStart > 0) {
        _rxBuffer = Uint8List.fromList(_rxBuffer.sublist(frameStart));
      }
      final command = _rxBuffer[1];
      final status = _rxBuffer[2];
      final detail = _rxBuffer[3];
      _rxBuffer = Uint8List.fromList(_rxBuffer.sublist(6));
      _handleMaintenanceStatus(command, status, detail);
    }
  }

  void _handleMaintenanceStatus(int command, int status, int detail) {
    if (!mounted || command != _activeMaintenanceCommand) return;

    if (status == 0x00) {
      setState(() {
        _maintenanceStatus =
            'Motor $detail check running — output is time-limited.';
      });
      return;
    }

    _maintenanceTimer?.cancel();
    final success = status == 0x01;
    final message = success
        ? 'Motor $detail channel check completed.'
        : status == 0x03
        ? 'Board rejected the request. Disarm and set throttle to zero.'
        : 'Motor check failed or was interrupted.';
    setState(() {
      _maintenanceBusy = false;
      _activeMaintenanceCommand = null;
      _maintenanceStatus = message;
    });
    _showMessage(message);
  }

  void _showMessage(String message) {
    if (!mounted) return;
    ScaffoldMessenger.of(context)
      ..hideCurrentSnackBar()
      ..showSnackBar(SnackBar(content: Text(message)));
  }

  @override
  Widget build(BuildContext context) {
    final connected = _connection?.isConnected ?? false;
    final telemetryFresh = _hasFreshTelemetry;
    return Scaffold(
      appBar: AppBar(
        toolbarHeight: 52,
        titleSpacing: 16,
        title: const Row(
          children: [
            Icon(Icons.flight_takeoff, color: Colors.cyanAccent),
            SizedBox(width: 8),
            Column(
              crossAxisAlignment: CrossAxisAlignment.start,
              children: [
                Text(
                  'TM4C123',
                  style: TextStyle(fontSize: 15, fontWeight: FontWeight.w700),
                ),
                Text(
                  'FLIGHT CONTROL',
                  style: TextStyle(fontSize: 8, letterSpacing: 1.4),
                ),
              ],
            ),
          ],
        ),
        actions: [
          IconButton(
            onPressed: _showCalibrationTools,
            icon: const Icon(Icons.build_circle_outlined),
            tooltip: 'Motor channel checks',
          ),
          IconButton(
            onPressed: _showDiagnostics,
            icon: const Icon(Icons.monitor_heart_outlined),
            tooltip: 'Diagnostics',
          ),
          IconButton(
            onPressed: _refreshDevices,
            icon: const Icon(Icons.refresh),
            tooltip: 'Refresh devices',
          ),
          IconButton(
            onPressed: _commandInProgress
                ? null
                : (connected ? _disconnect : _chooseDevice),
            icon: Icon(connected ? Icons.link_off : Icons.bluetooth_searching),
            tooltip: connected ? 'Disconnect' : 'Connect controller',
          ),
        ],
      ),
      body: SafeArea(
        child: LayoutBuilder(
          builder: (context, constraints) {
            final compact = constraints.maxHeight < 360;
            final sideWidth = constraints.maxWidth * .30;
            return Padding(
              padding: EdgeInsets.fromLTRB(
                10,
                compact ? 4 : 8,
                10,
                compact ? 4 : 8,
              ),
              child: Row(
                crossAxisAlignment: CrossAxisAlignment.stretch,
                children: [
                  SizedBox(
                    width: sideWidth,
                    child: Column(
                      children: [
                        SizedBox(
                          height: compact ? 28 : 34,
                          child: _sectionHeading(
                            'LEFT CONTROL',
                            'THROTTLE · YAW',
                          ),
                        ),
                        Expanded(
                          child: _stickSection(
                            label: 'THROTTLE / YAW',
                            hint: 'UP: THROTTLE · LEFT/RIGHT: YAW',
                            enabled:
                                connected &&
                                !_commandInProgress &&
                                !_maintenanceBusy,
                            value: _leftStick,
                            compact: compact,
                            onChanged: (value) {
                              setState(() => _leftStick = value);
                              // The 50 ms heartbeat sends the latest stick
                              // position. Do not enqueue one Bluetooth write
                              // for every touch event; that can flood the
                              // Android output stream while dragging.
                            },
                            onEnd: () {
                              setState(() => _leftStick = Offset.zero);
                              unawaited(_sendControlPacket());
                            },
                          ),
                        ),
                      ],
                    ),
                  ),
                  Expanded(
                    child: Column(
                      children: [
                        SizedBox(
                          height: compact ? 28 : 34,
                          child: _sectionHeading(
                            'FLIGHT INSTRUMENTS',
                            'LIVE BOARD DATA',
                          ),
                        ),
                        Expanded(
                          child: Column(
                            children: [
                              _connectionBar(connected),
                              SizedBox(height: compact ? 4 : 6),
                              _flightStateCard(
                                connected,
                                telemetryFresh,
                                compact: compact,
                              ),
                              SizedBox(height: compact ? 4 : 6),
                              Expanded(child: _attitudePanel(compact: compact)),
                              if (!compact)
                                const Padding(
                                  padding: EdgeInsets.only(top: 4),
                                  child: Text(
                                    'NO GPS / ALTITUDE SENSOR DATA',
                                    style: TextStyle(
                                      fontSize: 7,
                                      color: Colors.white38,
                                      letterSpacing: .6,
                                    ),
                                  ),
                                ),
                            ],
                          ),
                        ),
                      ],
                    ),
                  ),
                  const SizedBox(width: 10),
                  SizedBox(
                    width: sideWidth,
                    child: Column(
                      children: [
                        SizedBox(
                          height: compact ? 28 : 34,
                          child: _sectionHeading(
                            'RIGHT CONTROL',
                            'PITCH · ROLL',
                          ),
                        ),
                        Expanded(
                          child: _stickSection(
                            label: 'PITCH / ROLL',
                            hint: 'UP/DOWN: PITCH · LEFT/RIGHT: ROLL',
                            enabled:
                                connected &&
                                !_commandInProgress &&
                                !_maintenanceBusy,
                            value: _rightStick,
                            compact: compact,
                            onChanged: (value) {
                              setState(() => _rightStick = value);
                              // The heartbeat sends the latest stick position
                              // at a stable rate instead of flooding SPP with
                              // touch-move packets.
                            },
                            onEnd: () {
                              setState(() => _rightStick = Offset.zero);
                              unawaited(_sendControlPacket());
                            },
                          ),
                        ),
                      ],
                    ),
                  ),
                ],
              ),
            );
          },
        ),
      ),
    );
  }

  double _attitudeRoll = 0;
  double _attitudePitch = 0;
  double _attitudeYaw = 0;

  Widget _attitudePanel({required bool compact}) {
    final size = compact ? 10.0 : 11.0;
    return Card(
      clipBehavior: Clip.antiAlias,
      margin: EdgeInsets.zero,
      child: Column(
        children: [
          Padding(
            padding: EdgeInsets.fromLTRB(10, compact ? 5 : 8, 10, 3),
            child: Row(
              children: [
                const Icon(Icons.explore, size: 14, color: Colors.cyanAccent),
                const SizedBox(width: 6),
                const Expanded(
                  child: Text(
                    'ATTITUDE',
                    style: TextStyle(
                      fontSize: 10,
                      fontWeight: FontWeight.bold,
                      letterSpacing: .8,
                    ),
                  ),
                ),
                Text(
                  _hasFreshTelemetry ? 'LIVE' : 'NO DATA',
                  style: TextStyle(
                    fontSize: 8,
                    color: _hasFreshTelemetry
                        ? Colors.greenAccent
                        : Colors.orangeAccent,
                  ),
                ),
              ],
            ),
          ),
          Expanded(
            child: ClipRect(
              child: CustomPaint(
                painter: ArtificialHorizonPainter(
                  roll: _hasFreshTelemetry ? _attitudeRoll : 0,
                  pitch: _hasFreshTelemetry ? _attitudePitch : 0,
                  active: _hasFreshTelemetry,
                ),
                child: const SizedBox.expand(),
              ),
            ),
          ),
          Padding(
            padding: EdgeInsets.fromLTRB(6, 4, 6, compact ? 4 : 7),
            child: Row(
              mainAxisAlignment: MainAxisAlignment.spaceEvenly,
              children: [
                _attitudeValue(
                  'ROLL',
                  _hasFreshTelemetry ? _attitudeRoll : null,
                  size,
                ),
                _attitudeValue(
                  'PITCH',
                  _hasFreshTelemetry ? _attitudePitch : null,
                  size,
                ),
                _attitudeValue(
                  'YAW',
                  _hasFreshTelemetry ? _attitudeYaw : null,
                  size,
                ),
              ],
            ),
          ),
          if (!compact)
            Padding(
              padding: const EdgeInsets.fromLTRB(8, 0, 8, 8),
              child: Text(
                'MOTORS  $_motorOutputs     ·     $_fault',
                maxLines: 1,
                overflow: TextOverflow.ellipsis,
                style: const TextStyle(fontSize: 8, color: Colors.white60),
              ),
            ),
        ],
      ),
    );
  }

  Widget _attitudeValue(String label, double? value, double size) {
    return Column(
      children: [
        Text(
          label,
          style: const TextStyle(
            fontSize: 7,
            color: Colors.white54,
            letterSpacing: .8,
          ),
        ),
        Text(
          value == null ? '--' : '${value.toStringAsFixed(1)}°',
          style: TextStyle(
            fontSize: size,
            fontWeight: FontWeight.w700,
            color: Colors.white,
          ),
        ),
      ],
    );
  }

  Widget _flightStateCard(
    bool connected,
    bool telemetryFresh, {
    required bool compact,
  }) {
    final color = !connected
        ? Colors.redAccent
        : !telemetryFresh
        ? Colors.orangeAccent
        : _firmwareArmed
        ? Colors.orangeAccent
        : Colors.greenAccent;
    final label = !connected
        ? 'DISCONNECTED'
        : !telemetryFresh
        ? 'WAITING FOR LIVE DATA'
        : _firmwareArmed
        ? 'ARMED'
        : 'DISARMED';
    return Card(
      margin: EdgeInsets.zero,
      child: Padding(
        padding: EdgeInsets.all(compact ? 6 : 9),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.stretch,
          children: [
            Row(
              children: [
                Icon(Icons.circle, size: 12, color: color),
                SizedBox(width: compact ? 5 : 7),
                Expanded(
                  child: Text(
                    label,
                    maxLines: 1,
                    overflow: TextOverflow.ellipsis,
                    style: TextStyle(
                      color: color,
                      fontWeight: FontWeight.w800,
                      letterSpacing: .8,
                      fontSize: compact ? 9 : 10,
                    ),
                  ),
                ),
                if (_lastRx != null)
                  Text(
                    '${DateTime.now().difference(_lastRx!).inMilliseconds} ms',
                    style: const TextStyle(fontSize: 8, color: Colors.white54),
                  ),
              ],
            ),
            SizedBox(height: compact ? 2 : 4),
            Text(
              _status,
              maxLines: 1,
              overflow: TextOverflow.ellipsis,
              style: const TextStyle(fontSize: 9, color: Colors.white70),
            ),
            if (_maintenanceStatus != 'Idle')
              Padding(
                padding: const EdgeInsets.only(top: 3),
                child: Text(
                  _maintenanceStatus,
                  maxLines: 2,
                  overflow: TextOverflow.ellipsis,
                  style: const TextStyle(fontSize: 8, color: Colors.cyanAccent),
                ),
              ),
            SizedBox(height: compact ? 4 : 7),
            FilledButton.icon(
              onPressed:
                  connected &&
                      telemetryFresh &&
                      !_commandInProgress &&
                      !_maintenanceBusy
                  ? _toggleArmed
                  : null,
              style: FilledButton.styleFrom(
                backgroundColor: _firmwareArmed
                    ? Colors.red.shade700
                    : Colors.green.shade700,
                minimumSize: Size(0, compact ? 32 : 38),
                padding: const EdgeInsets.symmetric(vertical: 4, horizontal: 8),
              ),
              icon: Icon(
                _firmwareArmed
                    ? Icons.stop_circle_outlined
                    : Icons.flight_takeoff,
                size: compact ? 14 : 16,
              ),
              label: Text(
                _commandInProgress
                    ? 'SENDING COMMAND…'
                    : _firmwareArmed
                    ? 'DISARM VEHICLE'
                    : 'ARM VEHICLE',
                maxLines: 1,
                style: TextStyle(
                  fontWeight: FontWeight.bold,
                  letterSpacing: .7,
                  fontSize: compact ? 9 : 10,
                ),
              ),
            ),
            if (!telemetryFresh && !compact)
              const Padding(
                padding: EdgeInsets.only(top: 4),
                child: Text(
                  'WAITING FOR LIVE DATA TO ENABLE ARM',
                  textAlign: TextAlign.center,
                  maxLines: 1,
                  overflow: TextOverflow.ellipsis,
                  style: TextStyle(fontSize: 7, color: Colors.orangeAccent),
                ),
              ),
          ],
        ),
      ),
    );
  }

  Widget _sectionHeading(String title, String subtitle) {
    return Row(
      children: [
        Expanded(
          child: Text(
            title,
            style: const TextStyle(
              fontWeight: FontWeight.bold,
              letterSpacing: 1,
              fontSize: 11,
            ),
          ),
        ),
        Text(
          subtitle,
          style: const TextStyle(fontSize: 8, color: Colors.white54),
        ),
      ],
    );
  }

  Widget _connectionBar(bool connected) {
    return Card(
      margin: EdgeInsets.zero,
      child: ListTile(
        dense: true,
        visualDensity: const VisualDensity(horizontal: -3, vertical: -4),
        contentPadding: const EdgeInsets.symmetric(horizontal: 8),
        leading: Icon(
          connected ? Icons.bluetooth_connected : Icons.bluetooth_disabled,
          color: connected ? Colors.greenAccent : Colors.redAccent,
        ),
        title: Text(
          connected ? 'BLUETOOTH CONNECTED' : 'CONTROLLER OFFLINE',
          maxLines: 1,
          overflow: TextOverflow.ellipsis,
          style: const TextStyle(fontSize: 9, fontWeight: FontWeight.bold),
        ),
        subtitle: Text(
          _selectedName,
          maxLines: 1,
          overflow: TextOverflow.ellipsis,
          style: const TextStyle(fontSize: 8),
        ),
        trailing: Text(
          connected ? 'SPP · 9600' : 'HC-05',
          style: const TextStyle(fontSize: 8),
        ),
      ),
    );
  }

  Widget _debugPanel() {
    final boardState = !_hasTelemetry
        ? 'WAITING_FOR_TELEMETRY'
        : (_firmwareArmed ? 'ARMED' : 'DISARMED');
    final command =
        'T:${((-_leftStick.dy).clamp(0.0, 1.0) * 255).round()}  Y:${((_leftStick.dx * 127) + 127).round()}  P:${((-_rightStick.dy * 127) + 127).round()}  R:${((_rightStick.dx * 127) + 127).round()}';
    return Padding(
      padding: const EdgeInsets.symmetric(horizontal: 16, vertical: 4),
      child: Card(
        child: ExpansionTile(
          dense: true,
          title: const Text('Firmware health & debug'),
          subtitle: Text('$_fault  •  motors $_motorOutputs'),
          children: [
            Padding(
              padding: const EdgeInsets.fromLTRB(16, 0, 16, 12),
              child: Text(
                'SPP TX packets: $_txPackets  bytes: $_txBytes\n'
                'RX bytes: $_rxBytes  telemetry: $_telemetryFrames\n'
                'Firmware: $_fault (code $_faultCode)  state: $boardState\n'
                'Board accepted throttle: ${_acceptedThrottle ?? '-'}  IMU: ${_imuHealthy ? 'HEALTHY' : 'FAILED'}\n'
                'Flight task: ${_flightStatus == null ? '-' : const ['STARTING', 'IMU READ FAILED', 'IDLE/ZERO THROTTLE', 'LEGACY MIXER STATUS', 'MOTOR CHECK', 'STATE UPDATE LOCK FAILED', 'MIXER COMMIT VERIFIED', 'MIXER RESULT ZERO', 'MOTOR STATE READBACK MISMATCH', 'TELEMETRY SNAPSHOT ZERO', 'NON-FINITE PID STATE', 'NON-FINITE CONTROL INPUT', 'NON-FINITE PID OUTPUT', 'NON-FINITE MIXER OUTPUT'][_flightStatus!]}  cycles: $_flightCycles  stack free min: $_flightStackHighWater words\n'
                'Command: $command\n'
                'Motors: $_motorOutputs  last RX: ${_lastRx ?? '-'}\n'
                'Last packet: $_lastPacket\n'
                'Last error: $_lastError',
                style: const TextStyle(fontFamily: 'monospace', fontSize: 12),
              ),
            ),
          ],
        ),
      ),
    );
  }

  void _showDiagnostics() {
    showModalBottomSheet<void>(
      context: context,
      showDragHandle: true,
      isScrollControlled: true,
      builder: (context) => SafeArea(
        child: SingleChildScrollView(
          padding: const EdgeInsets.only(bottom: 16),
          child: _debugPanel(),
        ),
      ),
    );
  }

  Widget _stickSection({
    required String label,
    required String hint,
    required bool enabled,
    required Offset value,
    required bool compact,
    required ValueChanged<Offset> onChanged,
    required VoidCallback onEnd,
  }) {
    return Card(
      margin: EdgeInsets.zero,
      clipBehavior: Clip.antiAlias,
      child: Padding(
        padding: EdgeInsets.fromLTRB(8, compact ? 4 : 7, 8, compact ? 4 : 7),
        child: Column(
          mainAxisSize: MainAxisSize.max,
          children: [
            Text(
              label,
              maxLines: 1,
              overflow: TextOverflow.ellipsis,
              style: TextStyle(
                fontWeight: FontWeight.bold,
                letterSpacing: .8,
                fontSize: compact ? 9 : 10,
              ),
            ),
            SizedBox(height: compact ? 1 : 3),
            Text(
              hint,
              maxLines: 1,
              overflow: TextOverflow.ellipsis,
              textAlign: TextAlign.center,
              style: TextStyle(
                color: Colors.white54,
                fontSize: compact ? 7 : 8,
              ),
            ),
            Text(
              label.startsWith('THROTTLE')
                  ? 'T ${((-value.dy).clamp(0.0, 1.0) * 255).round()}  ·  Y ${((value.dx * 127) + 127).round()}'
                  : 'P ${((-value.dy * 127) + 127).round()}  ·  R ${((value.dx * 127) + 127).round()}',
              style: TextStyle(
                color: Colors.cyanAccent,
                fontSize: compact ? 8 : 9,
              ),
            ),
            Expanded(
              child: LayoutBuilder(
                builder: (context, constraints) {
                  final padSize = constraints.maxWidth < constraints.maxHeight
                      ? constraints.maxWidth
                      : constraints.maxHeight;
                  return Center(
                    child: SizedBox.square(
                      dimension: padSize,
                      child: Opacity(
                        opacity: enabled ? 1 : .4,
                        child: JoystickPad(
                          value: value,
                          enabled: enabled,
                          onChanged: onChanged,
                          onEnd: onEnd,
                        ),
                      ),
                    ),
                  );
                },
              ),
            ),
          ],
        ),
      ),
    );
  }
}

class JoystickPad extends StatelessWidget {
  const JoystickPad({
    required this.value,
    required this.enabled,
    required this.onChanged,
    required this.onEnd,
    super.key,
  });

  final Offset value;
  final bool enabled;
  final ValueChanged<Offset> onChanged;
  final VoidCallback onEnd;

  Offset _normalise(Offset local, Size size) {
    final centre = Offset(size.width / 2, size.height / 2);
    final radius = size.shortestSide * .38;
    final delta = local - centre;
    final limited = delta.distance > radius
        ? Offset.fromDirection(delta.direction, radius)
        : delta;
    return Offset(limited.dx / radius, limited.dy / radius);
  }

  @override
  Widget build(BuildContext context) {
    return LayoutBuilder(
      builder: (context, constraints) {
        final size = Size(constraints.maxWidth, constraints.maxHeight);
        return GestureDetector(
          behavior: HitTestBehavior.opaque,
          onPanDown: enabled
              ? (details) => onChanged(_normalise(details.localPosition, size))
              : null,
          onPanStart: enabled
              ? (details) => onChanged(_normalise(details.localPosition, size))
              : null,
          onPanUpdate: enabled
              ? (details) => onChanged(_normalise(details.localPosition, size))
              : null,
          onPanEnd: enabled ? (_) => onEnd() : null,
          onPanCancel: enabled ? onEnd : null,
          child: CustomPaint(
            painter: _JoystickPainter(value),
            child: const SizedBox.expand(),
          ),
        );
      },
    );
  }
}

class _JoystickPainter extends CustomPainter {
  _JoystickPainter(this.value);
  final Offset value;

  @override
  void paint(Canvas canvas, Size size) {
    final centre = Offset(size.width / 2, size.height / 2);
    final radius = size.shortestSide * .44;
    final pad = Paint()..color = const Color(0xff1d2935);
    final ring = Paint()
      ..color = Colors.cyan.withValues(alpha: .6)
      ..style = PaintingStyle.stroke
      ..strokeWidth = 2;
    canvas.drawCircle(centre, radius, pad);
    canvas.drawCircle(centre, radius, ring);
    canvas.drawLine(
      Offset(centre.dx - radius, centre.dy),
      Offset(centre.dx + radius, centre.dy),
      ring,
    );
    canvas.drawLine(
      Offset(centre.dx, centre.dy - radius),
      Offset(centre.dx, centre.dy + radius),
      ring,
    );
    final knobCentre =
        centre + Offset(value.dx, value.dy) * (size.shortestSide * .38);
    canvas.drawCircle(
      knobCentre,
      size.shortestSide * .13,
      Paint()..color = Colors.cyan,
    );
    canvas.drawCircle(
      knobCentre,
      size.shortestSide * .13,
      Paint()
        ..color = Colors.white
        ..style = PaintingStyle.stroke
        ..strokeWidth = 2,
    );
  }

  @override
  bool shouldRepaint(covariant _JoystickPainter oldDelegate) =>
      oldDelegate.value != value;
}

class ArtificialHorizonPainter extends CustomPainter {
  const ArtificialHorizonPainter({
    required this.roll,
    required this.pitch,
    required this.active,
  });

  final double roll;
  final double pitch;
  final bool active;

  @override
  void paint(Canvas canvas, Size size) {
    final bounds = Offset.zero & size;
    canvas.save();
    canvas.clipRect(bounds);

    final centre = Offset(size.width / 2, size.height / 2);
    final pitchOffset = (pitch.clamp(-45.0, 45.0) / 45.0) * size.height * .38;
    canvas.translate(centre.dx, centre.dy + pitchOffset);
    canvas.rotate(-roll * 3.141592653589793 / 180);

    final sky = Paint()..color = const Color(0xff174c73);
    final ground = Paint()..color = const Color(0xff735333);
    final horizon = Paint()
      ..color = Colors.white
      ..strokeWidth = 2;
    canvas.drawRect(
      Rect.fromCenter(
        center: Offset.zero,
        width: size.width * 4,
        height: size.height * 4,
      ),
      ground,
    );
    canvas.drawRect(
      Rect.fromCenter(
        center: Offset(0, -size.height * 2),
        width: size.width * 4,
        height: size.height * 4,
      ),
      sky,
    );
    canvas.drawLine(
      Offset(-size.width * 2, 0),
      Offset(size.width * 2, 0),
      horizon,
    );

    final marks = Paint()
      ..color = Colors.white.withValues(alpha: .8)
      ..strokeWidth = 1;
    for (var degrees = -30; degrees <= 30; degrees += 10) {
      if (degrees == 0) continue;
      final y = -degrees * size.height / 70;
      final halfWidth = degrees.abs() == 20
          ? size.width * .17
          : size.width * .12;
      canvas.drawLine(Offset(-halfWidth, y), Offset(halfWidth, y), marks);
    }

    canvas.restore();

    final centerPaint = Paint()
      ..color = active ? Colors.amberAccent : Colors.white54
      ..style = PaintingStyle.stroke
      ..strokeWidth = 2.2;
    canvas.drawLine(
      Offset(centre.dx - 25, centre.dy),
      Offset(centre.dx - 8, centre.dy),
      centerPaint,
    );
    canvas.drawLine(
      Offset(centre.dx + 8, centre.dy),
      Offset(centre.dx + 25, centre.dy),
      centerPaint,
    );
    canvas.drawCircle(centre, 3, Paint()..color = centerPaint.color);
    if (!active) {
      final textPainter = TextPainter(
        text: const TextSpan(
          text: 'WAITING FOR LIVE ATTITUDE',
          style: TextStyle(
            color: Colors.white70,
            fontSize: 8,
            fontWeight: FontWeight.w600,
            letterSpacing: .6,
          ),
        ),
        textDirection: TextDirection.ltr,
      )..layout(maxWidth: size.width);
      textPainter.paint(
        canvas,
        Offset(centre.dx - textPainter.width / 2, centre.dy + 15),
      );
    }
  }

  @override
  bool shouldRepaint(covariant ArtificialHorizonPainter oldDelegate) =>
      oldDelegate.roll != roll ||
      oldDelegate.pitch != pitch ||
      oldDelegate.active != active;
}
