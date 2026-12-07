const navItems = [...document.querySelectorAll('.nav-item')];
const views = [...document.querySelectorAll('.view')];
const title = document.querySelector('#view-title');
const sidebar = document.querySelector('#sidebar');
const connectButton = document.querySelector('#connect-usb');
const armButton = document.querySelector('#arm-button');
const bridgeStatusEl = document.querySelector('#bridge-status');
const bridgeFooterEl = document.querySelector('#bridge-footer');
const bridgeSyncEl = document.querySelector('#bridge-sync');
const latencyStatusEl = document.querySelector('#latency-status');
const modeStatusEl = document.querySelector('#mode-status');
const statusValueEl = document.querySelector('#status-value');
const statusMetaEl = document.querySelector('#status-meta');
const systemLogEl = document.querySelector('#system-log');
const attitudeValueEl = document.querySelector('#attitude-value');
const attitudeMetaEl = document.querySelector('#attitude-meta');
const motorsValueEl = document.querySelector('#motors-value');
const motorsMetaEl = document.querySelector('#motors-meta');
const faultValueEl = document.querySelector('#fault-value');
const faultMetaEl = document.querySelector('#fault-meta');
const rollReadoutEl = document.querySelector('#roll-readout');
const pitchReadoutEl = document.querySelector('#pitch-readout');
const yawReadoutEl = document.querySelector('#yaw-readout');
const usbCheckTextEl = document.querySelector('#usb-check-text');
const imuCheckTextEl = document.querySelector('#imu-check-text');
const gpsCheckTextEl = document.querySelector('#gps-check-text');
const radioCheckTextEl = document.querySelector('#radio-check-text');
const attitudeBadgeEl = document.querySelector('#attitude-badge');
const usbBannerEl = document.querySelector('#usb-banner');
const usbBannerTitleEl = document.querySelector('#banner-title');
const usbBannerMessageEl = document.querySelector('#banner-message');
const telemetryFrameCountEl = document.querySelector('#telemetry-frame-count');
const telemetryStateEl = document.querySelector('#telemetry-state');
const telemetryControlEl = document.querySelector('#telemetry-control');
const telemetryFlightEl = document.querySelector('#telemetry-flight');
const telemetryAttitudeEl = document.querySelector('#telemetry-attitude');
const telemetryMotorsEl = document.querySelector('#telemetry-motors');
const telemetryFaultEl = document.querySelector('#telemetry-fault');
const telemetryAgeEl = document.querySelector('#telemetry-age');
const commandLinkStateEl = document.querySelector('#command-link-state');
const commandValuesEl = document.querySelector('#command-values');
const acceptedCommandEl = document.querySelector('#accepted-command');
const txCountEl = document.querySelector('#tx-count');
const rxCountEl = document.querySelector('#rx-count');
const lastPacketEl = document.querySelector('#last-packet');
const diagnosticResultEl = document.querySelector('#diagnostic-result');
const joystickStateEl = document.querySelector('#joystick-state');
const leftStickEl = document.querySelector('#left-stick');
const rightStickEl = document.querySelector('#right-stick');
const leftStickReadoutEl = document.querySelector('#left-stick-readout');
const rightStickReadoutEl = document.querySelector('#right-stick-readout');
const missionNameEl = document.querySelector('#mission-name');
const waypointNameEl = document.querySelector('#waypoint-name');
const waypointLatEl = document.querySelector('#waypoint-lat');
const waypointLonEl = document.querySelector('#waypoint-lon');
const waypointAltEl = document.querySelector('#waypoint-alt');
const waypointListEl = document.querySelector('#waypoint-list');
const waypointCountEl = document.querySelector('#waypoint-count');
const waypointEmptyEl = document.querySelector('#waypoint-empty');
const missionStatusEl = document.querySelector('#mission-status');

let port = null;
let writer = null;
let reader = null;
let timer = null;
let rxBuffer = new Uint8Array(0);
let sendChain = Promise.resolve();
let connected = false;
let armed = false;
let lastTelemetryAt = 0;
let lastTelemetrySummary = '';
let telemetryFrames = 0;
let rxBytes = 0;
let txPackets = 0;
let txErrors = 0;
let invalidFrames = 0;
let lastFaultCode = null;
let lastMotorOutputs = [0, 0, 0, 0];
let acceptedThrottle = null;
let imuHealthy = false;
let flightStatus = null;
let flightCycles = 0;
let flightStackHighWater = 0;
let lastPacket = '--';
const control = { throttle: 0, yaw: 127, pitch: 127, roll: 127 };
let waypoints = [];
const missionStorageKey = 'tm4c123-gcs-mission-v1';

function appendLog(message) {
  const stamp = new Date().toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit', hour12: false });
  const existing = systemLogEl.textContent.trim();
  const next = existing ? `${stamp} ${message}\n${existing}` : `${stamp} ${message}`;
  systemLogEl.textContent = next.split('\n').slice(0, 10).join('\n');
}

function faultName(code) {
  const names = ['NONE', 'ARMED_OK', 'PIR_MOTION', 'LOW_BATTERY', 'RC_TIMEOUT', 'IMU_FAILURE', 'CONTROL_MATH'];
  return names[code] ?? `UNKNOWN(${code})`;
}

function flightStatusName(status) {
  return ['STARTING', 'IMU READ FAILED', 'IDLE / ZERO THROTTLE', 'LEGACY MIXER STATUS', 'MOTOR CHECK', 'STATE UPDATE LOCK FAILED', 'MIXER COMMIT VERIFIED', 'MIXER RESULT ZERO', 'MOTOR STATE READBACK MISMATCH', 'TELEMETRY SNAPSHOT ZERO', 'NON-FINITE PID STATE', 'NON-FINITE CONTROL INPUT', 'NON-FINITE PID OUTPUT', 'NON-FINITE MIXER OUTPUT'][status] ?? `UNKNOWN(${status})`;
}

function renderWaypoints() {
  waypointListEl.replaceChildren();
  waypointCountEl.textContent = `${waypoints.length} ${waypoints.length === 1 ? 'point' : 'points'}`;
  waypointEmptyEl.hidden = waypoints.length > 0;

  waypoints.forEach((point, index) => {
    const row = document.createElement('div');
    row.className = 'waypoint-row';
    const number = document.createElement('span');
    number.className = 'waypoint-index';
    number.textContent = String(index + 1).padStart(2, '0');
    const name = document.createElement('b');
    name.textContent = point.name;
    const latitude = document.createElement('span');
    latitude.className = 'waypoint-coordinate';
    latitude.textContent = `Lat ${point.latitude.toFixed(6)}`;
    const longitude = document.createElement('span');
    longitude.className = 'waypoint-coordinate';
    longitude.textContent = `Lon ${point.longitude.toFixed(6)}`;
    const altitude = document.createElement('span');
    altitude.className = 'waypoint-coordinate';
    altitude.textContent = `${point.altitude.toFixed(1)} m`;
    const remove = document.createElement('button');
    remove.className = 'waypoint-remove';
    remove.type = 'button';
    remove.textContent = 'Remove';
    remove.setAttribute('aria-label', `Remove waypoint ${index + 1}`);
    remove.addEventListener('click', () => {
      waypoints.splice(index, 1);
      renderWaypoints();
      missionStatusEl.textContent = 'Route changed. Save locally to keep the update.';
    });
    row.append(number, name, latitude, longitude, altitude, remove);
    waypointListEl.append(row);
  });
}

function loadMission() {
  try {
    const stored = localStorage.getItem(missionStorageKey);
    if (!stored) return;
    const mission = JSON.parse(stored);
    if (!mission || typeof mission.name !== 'string' || !Array.isArray(mission.waypoints)) {
      throw new Error('Stored route has an invalid format');
    }
    waypoints = mission.waypoints.filter((point) =>
      point && typeof point.name === 'string' &&
      Number.isFinite(point.latitude) && Number.isFinite(point.longitude) &&
      Number.isFinite(point.altitude)
    );
    missionNameEl.value = mission.name;
    missionStatusEl.textContent = `Loaded "${mission.name}" from this browser.`;
    renderWaypoints();
  } catch (error) {
    missionStatusEl.textContent = `Could not load the saved route: ${error}`;
  }
}

function updateDriverStatus() {
  if (connected) {
    const telemetryFresh = lastTelemetryAt > 0 && Date.now() - lastTelemetryAt <= 1000;
    usbBannerEl.style.display = 'none';
    bridgeStatusEl.innerHTML = '<span class="bridge-dot"></span>USB connected';
    bridgeFooterEl.textContent = port?.getInfo ? 'Serial link active' : 'USB serial open';
    bridgeSyncEl.textContent = lastTelemetryAt ? `Last frame ${Math.round((Date.now() - lastTelemetryAt) / 1000)}s ago` : 'Waiting for telemetry';
    latencyStatusEl.textContent = lastTelemetryAt ? `Latency ${Math.min(255, Math.max(20, Date.now() - lastTelemetryAt))} ms` : 'Latency waiting';
    modeStatusEl.textContent = !telemetryFresh ? 'Mode: telemetry stale' : (armed ? 'Mode: armed' : 'Mode: disarmed');
    statusValueEl.textContent = !telemetryFresh ? (lastTelemetryAt ? 'Telemetry stale' : 'Waiting') : (armed ? 'Armed' : 'Disarmed');
    statusValueEl.classList.toggle('status-unknown', !telemetryFresh || !armed);
    statusMetaEl.textContent = !telemetryFresh ? 'Waiting for current board data' : (armed ? 'Board reports armed' : 'Board reports disarmed');
    usbCheckTextEl.textContent = 'USB serial open';
    radioCheckTextEl.textContent = 'Bridge active';
    armButton.textContent = armed ? 'Disarm vehicle' : 'Arm vehicle';
    armButton.disabled = !telemetryFresh ||
      ![0, 1].includes(lastFaultCode) ||
      (!armed && !imuHealthy);
    joystickStateEl.textContent = 'LIVE CONTROL';
    joystickStateEl.classList.remove('badge-neutral');
    leftStickEl.classList.remove('disabled');
    rightStickEl.classList.remove('disabled');
    commandLinkStateEl.textContent = telemetryFresh ? 'USB LIVE' : 'WAITING FOR BOARD';
    commandLinkStateEl.classList.toggle('badge-neutral', !telemetryFresh);
  } else {
    usbBannerEl.style.display = 'flex';
    usbBannerTitleEl.textContent = 'USB LINK REQUIRED';
    usbBannerMessageEl.textContent = 'Connect directly to the TM4C123 over USB before arming or reading telemetry. Static values are disabled until the board is physically connected.';
    bridgeStatusEl.innerHTML = '<span class="bridge-dot"></span>USB offline';
    bridgeFooterEl.textContent = 'USB not connected';
    bridgeSyncEl.textContent = 'Waiting for serial data';
    latencyStatusEl.textContent = 'Latency waiting';
    modeStatusEl.textContent = 'Mode: waiting';
    statusValueEl.textContent = 'Offline';
    statusValueEl.classList.add('status-unknown');
    statusMetaEl.textContent = 'Awaiting USB link';
    usbCheckTextEl.textContent = 'Awaiting device connection';
    radioCheckTextEl.textContent = 'Waiting for USB bridge';
    armButton.textContent = 'Arm vehicle';
    armButton.disabled = true;
    joystickStateEl.textContent = 'USB REQUIRED';
    leftStickEl.classList.add('disabled');
    rightStickEl.classList.add('disabled');
    commandLinkStateEl.textContent = 'USB REQUIRED';
    commandLinkStateEl.classList.add('badge-neutral');
  }
  updateCommandDiagnostics();
}

function resetTelemetryCards() {
  attitudeValueEl.textContent = 'Waiting…';
  attitudeMetaEl.textContent = 'No telemetry';
  motorsValueEl.textContent = 'Waiting…';
  motorsMetaEl.textContent = 'No telemetry';
  faultValueEl.textContent = 'Waiting…';
  faultMetaEl.textContent = 'No telemetry';
  rollReadoutEl.textContent = '--';
  pitchReadoutEl.textContent = '--';
  yawReadoutEl.textContent = '--';
  imuCheckTextEl.textContent = 'Waiting for telemetry';
  gpsCheckTextEl.textContent = 'No fix until telemetry is present';
  attitudeBadgeEl.textContent = 'WAITING';
  telemetryFrameCountEl.textContent = `${telemetryFrames} FRAMES`;
  telemetryStateEl.textContent = 'Waiting for telemetry';
  telemetryControlEl.textContent = 'Waiting for telemetry';
  telemetryFlightEl.textContent = 'Waiting for telemetry';
  telemetryAttitudeEl.textContent = 'Roll -- · Pitch -- · Yaw --';
  telemetryMotorsEl.textContent = 'M1 -- · M2 -- · M3 -- · M4 --';
  telemetryFaultEl.textContent = 'Waiting for telemetry';
  telemetryAgeEl.textContent = 'No valid frame received';
}

function checksum(bytes) {
  return bytes.reduce((acc, value) => acc ^ value, 0);
}

function updateCommandDiagnostics() {
  commandValuesEl.textContent = `T ${control.throttle} · Y ${control.yaw} · P ${control.pitch} · R ${control.roll}`;
  acceptedCommandEl.textContent = acceptedThrottle == null
    ? 'Throttle -- · IMU --'
    : `Throttle ${acceptedThrottle} · IMU ${imuHealthy ? 'HEALTHY' : 'FAILED'}`;
  txCountEl.textContent = `${txPackets} packets · ${txErrors} errors`;
  rxCountEl.textContent = `${rxBytes} bytes · ${telemetryFrames} valid frames · ${invalidFrames} invalid`;
  lastPacketEl.textContent = lastPacket;

  let message;
  let state = 'neutral';
  if (!connected) {
    message = 'Connect the USB cable and select the board serial port.';
  } else if (!lastTelemetryAt) {
    message = 'USB is open, but no valid board telemetry has arrived yet. Check the selected COM port and firmware baud rate (115200).';
  } else if (Date.now() - lastTelemetryAt > 1000) {
    message = 'Telemetry is stale. The USB link stopped delivering valid board frames.';
    state = 'bad';
  } else if (lastFaultCode === 4) {
    message = 'Board reports RC_TIMEOUT: it is not receiving valid control packets. Check USB RX wiring/port and packet parsing.';
    state = 'bad';
  } else if (lastFaultCode === 5) {
    message = 'Board reports IMU_FAILURE. Firmware is disarming and keeping motor outputs at zero because it cannot read the MPU6050. Fix the sensor/I2C/startup calibration before flight.';
    state = 'bad';
  } else if (lastFaultCode === 6 && flightStatus === 10) {
    message = 'The board recovered a non-finite PID state, reset the controller, and disarmed safely. Re-arm deliberately; if this repeats, inspect the IMU and PID state.';
    state = 'bad';
  } else if (lastFaultCode === 6) {
    message = `Board latched CONTROL_MATH after detecting ${flightStatusName(flightStatus)}. It has disarmed and held PWM at minimum; power-cycle the board after recording this status.`;
    state = 'bad';
  } else if (lastFaultCode === 3) {
    message = 'Board reports LOW_BATTERY. Do not arm until the firmware fault is cleared and the power source is verified.';
    state = 'bad';
  } else if (lastFaultCode === 2) {
    message = 'Board reports PIR_MOTION and may reject arming. Clear the motion condition and check the board fault status.';
    state = 'bad';
  } else if (!imuHealthy) {
    message = `The board reports IMU unhealthy and has accepted throttle ${acceptedThrottle ?? '--'}. Its flight-control safety interlock keeps motor outputs at zero until the MPU6050 is working.`;
    state = 'bad';
  } else if (!armed) {
    message = `Board telemetry is live and reports ${faultName(lastFaultCode)}. Motor outputs are expected to stay at zero while disarmed.`;
  } else if (acceptedThrottle !== control.throttle) {
    message = `The browser requests throttle ${control.throttle}, but firmware telemetry shows it accepted ${acceptedThrottle ?? '--'}. Compare the packet with USB wiring and firmware receive parsing.`;
    state = 'bad';
  } else if (control.throttle === 0) {
    message = 'Board reports ARMED, but throttle is zero. Hold the left joystick upward to send non-zero throttle (props removed).';
  } else if (flightStatus === 1) {
    message = 'The flight-control task reports an IMU read failure and is holding motor outputs at zero. Check the MPU6050/I2C connection and restart the board.';
    state = 'bad';
  } else if (flightStatus === 2) {
    message = `The flight-control task is running but selected its idle interlock (not armed or its local throttle is zero). Board telemetry accepts ${acceptedThrottle}; check the flight-task state and cycle counter.`;
    state = 'bad';
  } else if (flightStatus === 0) {
    message = 'The flight-control task has not reported a cycle yet. Check the task/scheduler state; motor commands are not being calculated.';
    state = 'bad';
  } else if (flightStatus === 3 && lastMotorOutputs.every((value) => value === 0)) {
    message = 'The flight-control task reports it is mixing outputs, but its telemetry motor commands are zero. Inspect the mixer/state update path; these are commanded values, not electrical measurements.';
    state = 'bad';
  } else if (flightStatus === 4) {
    message = 'The flight-control task is occupied with a motor-channel check, not normal flight output.';
  } else if (flightStatus === 5) {
    message = 'The flight-control task could not commit its calculated motor commands to shared state. PWM was held at minimum; check for a task holding the state mutex too long.';
    state = 'bad';
  } else if (flightStatus === 6 && lastMotorOutputs.every((value) => value === 0)) {
    message = 'This firmware confirms the mixer output was committed, but telemetry still reports all motors zero. The reported throttle and motor fields conflict; verify the flashed firmware image and inspect telemetry snapshot/serialization.';
    state = 'bad';
  } else if (flightStatus === 6) {
    message = `The firmware confirms the mixer output was committed (${lastMotorOutputs.join(', ')}). These are commanded values, not electrical measurements.`;
  } else if (flightStatus === 7) {
    message = 'The mixer calculated four zero outputs despite nonzero throttle. Firmware held PWM at minimum; inspect mixer arithmetic and input values.';
    state = 'bad';
  } else if (flightStatus === 8) {
    message = 'The mixer output differs from the immediate shared-state readback. Firmware held PWM at minimum; inspect motor-state memory and synchronization.';
    state = 'bad';
  } else if (flightStatus === 9) {
    message = 'The flight task committed nonzero mixer output, but the telemetry task read four zero motor values from shared state. This isolates the failure to shared-state snapshot/telemetry synchronization.';
    state = 'bad';
  } else if (flightStatus === 10) {
    message = 'The firmware recovered a non-finite PID state, reset its PID history, and disarmed. Re-arm only after confirming the IMU remains healthy.';
    state = 'bad';
  } else if (flightStatus >= 11 && flightStatus <= 13) {
    message = `The firmware detected ${flightStatusName(flightStatus)} (NaN or infinity). It disarmed and latched CONTROL_MATH; power-cycle after recording this status.`;
    state = 'bad';
  } else if (lastMotorOutputs.every((value) => value === 0)) {
    message = `The page sends throttle ${control.throttle}; the board reports flight state ${flightStatusName(flightStatus)} (${flightCycles} cycles, ${flightStackHighWater} stack words minimum free) but zero motor command values.`;
    state = 'bad';
  } else {
    message = `Board reports ARMED and nonzero motor outputs (${lastMotorOutputs.join(', ')}). USB joystick commands are reaching the flight-control output path.`;
    state = 'good';
  }
  diagnosticResultEl.textContent = message;
  diagnosticResultEl.dataset.state = state;
}

function sendPacket(type = 0x00) {
  const operation = sendChain.then(async () => {
    if (!writer || !connected) return false;
    const data = [type, control.throttle, control.pitch, control.roll, control.yaw];
    const packet = new Uint8Array([0xaa, ...data, checksum(data)]);
    await writer.write(packet);
    txPackets += 1;
    lastPacket = [...packet].map((byte) => byte.toString(16).padStart(2, '0')).join(' ').toUpperCase();
    updateCommandDiagnostics();
    return true;
  });
  sendChain = operation.then(() => {}, (error) => {
    txErrors += 1;
    updateCommandDiagnostics();
    appendLog(`USB write failed: ${error}`);
  });
  return operation;
}

function parseTelemetryFrame(buffer) {
  if (buffer.length < 31) return null;
  const frame = buffer.slice(0, 31);
  if (frame[0] !== 0x55 || frame[30] !== 0x66) return null;

  const view = new DataView(frame.buffer, frame.byteOffset, frame.byteLength);
  const faultCode = frame[21];
  const acceptedThrottleValue = frame[22];
  const imuOk = frame[23] === 1;
  const flightState = frame[24];
  const flightCycleCount = frame[25] | (frame[26] << 8);
  const stackHighWater = frame[27] | (frame[28] << 8);
  const roll = view.getFloat32(1, true);
  const pitch = view.getFloat32(5, true);
  const yaw = view.getFloat32(9, true);
  const motors = [
    view.getUint16(13, true),
    view.getUint16(15, true),
    view.getUint16(17, true),
    view.getUint16(19, true)
  ];

  let checksumValue = 0;
  for (let i = 1; i < 29; i += 1) checksumValue ^= frame[i];

  if (frame[29] !== checksumValue || faultCode > 6 || frame[23] > 1 ||
      flightState > 13 ||
      !Number.isFinite(roll) || !Number.isFinite(pitch) || !Number.isFinite(yaw)) {
    return null;
  }

  return {
    faultCode,
    acceptedThrottle: acceptedThrottleValue,
    imuOk,
    flightState,
    flightCycles: flightCycleCount,
    stackHighWater,
    roll,
    pitch,
    yaw,
    motors
  };
}

async function readTelemetry() {
  if (!port?.readable) return;
  reader = port.readable.getReader();

  try {
    while (true) {
      const { value, done } = await reader.read();
      if (done) break;
      if (!value || value.length === 0) continue;

      rxBytes += value.length;
      const combined = new Uint8Array(rxBuffer.length + value.length);
      combined.set(rxBuffer, 0);
      combined.set(value, rxBuffer.length);
      rxBuffer = combined;

      while (rxBuffer.length >= 31) {
        let start = -1;
        for (let index = 0; index <= rxBuffer.length - 31; index += 1) {
          if (rxBuffer[index] === 0x55) {
            start = index;
            break;
          }
        }
        if (start < 0) {
          rxBuffer = rxBuffer.slice(Math.max(0, rxBuffer.length - 30));
          break;
        }
        if (start > 0) rxBuffer = rxBuffer.slice(start);

        const frame = parseTelemetryFrame(rxBuffer);
        if (!frame) {
          invalidFrames += 1;
          rxBuffer = rxBuffer.slice(1);
          updateCommandDiagnostics();
          continue;
        }

        const {
          faultCode,
          acceptedThrottle: receivedThrottle,
          imuOk,
          flightState,
          flightCycles: receivedFlightCycles,
          stackHighWater: receivedStackHighWater,
          roll,
          pitch,
          yaw,
          motors
        } = frame;
        armed = faultCode === 1;
        lastFaultCode = faultCode;
        lastMotorOutputs = motors;
        acceptedThrottle = receivedThrottle;
        imuHealthy = imuOk;
        flightStatus = flightState;
        flightCycles = receivedFlightCycles;
        flightStackHighWater = receivedStackHighWater;
        lastTelemetryAt = Date.now();
        telemetryFrames += 1;
        const telemetrySummary = `${faultName(faultCode)}|${motors.join(',')}`;

        if (telemetrySummary !== lastTelemetrySummary) {
          appendLog(`Firmware: ${faultName(faultCode)} | motors ${motors.join(',')}`);
          lastTelemetrySummary = telemetrySummary;
        }

        attitudeValueEl.textContent = `${roll.toFixed(1)}° / ${pitch.toFixed(1)}°`;
        attitudeMetaEl.textContent = `Yaw ${yaw.toFixed(1)}°`;
        motorsValueEl.textContent = motors.join(' / ');
        motorsMetaEl.textContent = 'M1 / M2 / M3 / M4';
        faultValueEl.textContent = faultName(faultCode);
        faultMetaEl.textContent = `Code ${faultCode}`;
        rollReadoutEl.textContent = `${roll.toFixed(1)}°`;
        pitchReadoutEl.textContent = `${pitch.toFixed(1)}°`;
        yawReadoutEl.textContent = `${yaw.toFixed(1)}°`;
        imuCheckTextEl.textContent = `Telemetry OK • ${faultName(faultCode)}`;
        gpsCheckTextEl.textContent = 'GPS data is not provided by current firmware';
        attitudeBadgeEl.textContent = 'LIVE';
        telemetryFrameCountEl.textContent = `${telemetryFrames} FRAMES`;
        telemetryStateEl.textContent = armed ? 'ARMED' : 'DISARMED';
        telemetryControlEl.textContent = `Throttle ${receivedThrottle} accepted by board · IMU ${imuOk ? 'HEALTHY' : 'FAILED'}`;
        telemetryFlightEl.textContent = `${flightStatusName(flightState)} · ${receivedFlightCycles} cycles · ${receivedStackHighWater} stack words free minimum`;
        telemetryAttitudeEl.textContent = `Roll ${roll.toFixed(2)}° · Pitch ${pitch.toFixed(2)}° · Yaw ${yaw.toFixed(2)}°`;
        telemetryMotorsEl.textContent = `M1 ${motors[0]} · M2 ${motors[1]} · M3 ${motors[2]} · M4 ${motors[3]}`;
        telemetryFaultEl.textContent = `${faultName(faultCode)} (code ${faultCode})`;
        telemetryAgeEl.textContent = 'Just received';

        updateDriverStatus();
        const attitudeGraphic = document.querySelector('.attitude-stage svg g[transform^="translate"] g[transform^="rotate"]');
        attitudeGraphic?.setAttribute('transform', `rotate(${roll.toFixed(1)})`);
        rxBuffer = rxBuffer.slice(31);
      }
    }
  } catch (error) {
    appendLog(`USB read error: ${error}`);
    if (connected) {
      disconnect(false);
    }
  } finally {
    reader?.releaseLock();
    reader = null;
  }
}

async function connectUsb() {
  if (!('serial' in navigator)) {
    appendLog('Web Serial is unavailable. Use Chrome or Edge on localhost.');
    return;
  }

  if (!window.isSecureContext) {
    appendLog('This page must be served via localhost or HTTPS for Web Serial.');
    return;
  }

  try {
    port = await navigator.serial.requestPort();
    await port.open({ baudRate: 115200, dataBits: 8, stopBits: 1, parity: 'none', flowControl: 'none' });

    if (!port.writable || !port.readable) {
      throw new Error('Selected USB port does not provide a serial stream');
    }

    writer = port.writable.getWriter();
    connected = true;
    lastTelemetryAt = 0;
    lastTelemetrySummary = '';
    rxBuffer = new Uint8Array(0);
    telemetryFrames = 0;
    rxBytes = 0;
    txPackets = 0;
    txErrors = 0;
    invalidFrames = 0;
    lastFaultCode = null;
    lastMotorOutputs = [0, 0, 0, 0];
    acceptedThrottle = null;
    imuHealthy = false;
    flightStatus = null;
    flightCycles = 0;
    flightStackHighWater = 0;
    lastPacket = '--';
    updateDriverStatus();
    resetTelemetryCards();
    appendLog('USB serial connected at 115200 baud');
    connectButton.textContent = 'Disconnect USB';
    connectButton.disabled = false;
    usbBannerTitleEl.textContent = 'USB LINK ACTIVE';
    usbBannerMessageEl.textContent = 'Telemetry and control are live. The board is connected over USB.';
    usbBannerEl.style.display = 'flex';

    timer = setInterval(() => {
      sendPacket(0x00).catch(() => {});
    }, 50);

    void readTelemetry();
  } catch (error) {
    appendLog(`USB connection failed: ${error}`);
    connected = false;
    updateDriverStatus();
  }
}

async function disconnect(logDisconnect = true) {
  if (timer) {
    clearInterval(timer);
    timer = null;
  }

  if (logDisconnect && armed && writer && connected) {
    try {
      await sendPacket(0x02);
      await new Promise((resolve) => setTimeout(resolve, 50));
      await sendPacket(0x02);
      appendLog('Disarm packets sent before USB disconnect');
    } catch (error) {
      appendLog(`Could not confirm disarm before USB disconnect: ${error}`);
    }
  }

  try {
    if (reader) {
      await reader.cancel();
    }
  } catch (error) {
    // Ignore cancellation failures during disconnect.
  }

  if (writer) {
    writer.releaseLock();
    writer = null;
  }

  if (port) {
    try {
      await port.close();
    } catch (error) {
      // Ignore already-closed-port errors.
    }
  }

  port = null;
  connected = false;
  armed = false;
  lastFaultCode = null;
  lastTelemetryAt = 0;
  lastMotorOutputs = [0, 0, 0, 0];
  acceptedThrottle = null;
  imuHealthy = false;
  flightStatus = null;
  flightCycles = 0;
  flightStackHighWater = 0;
  rxBuffer = new Uint8Array(0);
  control.throttle = 0;
  control.yaw = 127;
  control.pitch = 127;
  control.roll = 127;
  updateJoystickReadouts();
  updateDriverStatus();
  resetTelemetryCards();
  connectButton.textContent = 'Connect USB';
  connectButton.disabled = false;
  armButton.disabled = true;
  usbBannerEl.style.display = 'flex';
  usbBannerTitleEl.textContent = 'USB LINK REQUIRED';
  usbBannerMessageEl.textContent = 'Connect directly to the TM4C123 over USB before arming or reading telemetry. Static values are disabled until the board is physically connected.';
  if (logDisconnect) {
    appendLog('USB disconnected');
  }
  updateCommandDiagnostics();
}

function selectView(name) {
  navItems.forEach((item) => item.classList.toggle('active', item.dataset.view === name));
  views.forEach((view) => view.classList.toggle('active', view.id === `view-${name}`));
  const active = navItems.find((item) => item.dataset.view === name);
  title.textContent = active?.textContent.trim() || 'Overview';
  sidebar.classList.remove('open');
}

navItems.forEach((item) => item.addEventListener('click', () => selectView(item.dataset.view)));
document.querySelector('#menu-toggle').addEventListener('click', () => sidebar.classList.toggle('open'));
document.querySelector('#theme-toggle').addEventListener('click', () => document.body.classList.toggle('light'));
document.querySelector('#fullscreen-toggle').addEventListener('click', () => {
  if (!document.fullscreenElement) document.documentElement.requestFullscreen?.();
  else document.exitFullscreen?.();
});
connectButton.addEventListener('click', () => {
  if (connected) {
    disconnect();
  } else {
    connectUsb();
  }
});
armButton.addEventListener('click', async () => {
  if (!connected) return;
  const nextArmed = !armed;
  appendLog(nextArmed ? 'Arming request sent to board' : 'Disarm request sent to board');
  armButton.disabled = true;
  try {
    await sendPacket(nextArmed ? 0x01 : 0x02);
  } catch (error) {
    appendLog(`Could not send arm command: ${error}`);
  } finally {
    armButton.disabled = !connected || !lastTelemetryAt || Date.now() - lastTelemetryAt > 1000;
  }
});

function updateJoystickReadouts() {
  leftStickReadoutEl.textContent = `Throttle ${control.throttle} · Yaw ${control.yaw}`;
  rightStickReadoutEl.textContent = `Pitch ${control.pitch} · Roll ${control.roll}`;
  updateCommandDiagnostics();
}

function setStickPosition(pad, event) {
  const bounds = pad.getBoundingClientRect();
  const radius = Math.min(bounds.width, bounds.height) * 0.38;
  const centerX = bounds.left + bounds.width / 2;
  const centerY = bounds.top + bounds.height / 2;
  let dx = event.clientX - centerX;
  let dy = event.clientY - centerY;
  const distance = Math.hypot(dx, dy);
  if (distance > radius) {
    dx = (dx / distance) * radius;
    dy = (dy / distance) * radius;
  }
  const x = Math.max(-1, Math.min(1, dx / radius));
  const y = Math.max(-1, Math.min(1, dy / radius));
  return { x, y, dx, dy };
}

function bindJoystick(pad, which) {
  let pointerId = null;
  pad.addEventListener('pointerdown', (event) => {
    if (!connected || pad.classList.contains('disabled')) return;
    event.preventDefault();
    pointerId = event.pointerId;
    pad.setPointerCapture(pointerId);
    updateStick(event);
  });
  pad.addEventListener('pointermove', (event) => {
    if (event.pointerId === pointerId) updateStick(event);
  });
  const release = (event) => {
    if (event.pointerId !== pointerId) return;
    pointerId = null;
    if (which === 'left') {
      control.throttle = 0;
      control.yaw = 127;
    } else {
      control.pitch = 127;
      control.roll = 127;
    }
    pad.querySelector('.stick-handle').style.transform = 'translate(-50%, -50%)';
    updateJoystickReadouts();
    sendPacket(0x00).catch(() => {});
  };
  pad.addEventListener('pointerup', release);
  pad.addEventListener('pointercancel', release);

  function updateStick(event) {
    const position = setStickPosition(pad, event);
    pad.querySelector('.stick-handle').style.transform = `translate(calc(-50% + ${position.dx}px), calc(-50% + ${position.dy}px))`;
    if (which === 'left') {
      control.throttle = Math.max(0, Math.round(-position.y * 255));
      control.yaw = Math.max(0, Math.min(255, Math.round(position.x * 127 + 127)));
    } else {
      control.pitch = Math.max(0, Math.min(255, Math.round(-position.y * 127 + 127)));
      control.roll = Math.max(0, Math.min(255, Math.round(position.x * 127 + 127)));
    }
    updateJoystickReadouts();
    // The 50 ms heartbeat sends the latest stick position. Avoid queuing a
    // USB write for every pointer-move event while dragging.
  }
}

bindJoystick(leftStickEl, 'left');
bindJoystick(rightStickEl, 'right');

document.querySelector('#add-waypoint').addEventListener('click', () => {
  const latitude = Number(waypointLatEl.value);
  const longitude = Number(waypointLonEl.value);
  const altitude = Number(waypointAltEl.value);
  if (!waypointLatEl.value || !waypointLonEl.value || !waypointAltEl.value ||
      !Number.isFinite(latitude) || !Number.isFinite(longitude) || !Number.isFinite(altitude) ||
      latitude < -90 || latitude > 90 || longitude < -180 || longitude > 180 || altitude < 0 || altitude > 10000) {
    missionStatusEl.textContent = 'Enter a valid latitude (−90 to 90), longitude (−180 to 180), and altitude (0 to 10000 m).';
    return;
  }

  const pointName = waypointNameEl.value.trim() || `Waypoint ${waypoints.length + 1}`;
  waypoints.push({ name: pointName, latitude, longitude, altitude });
  renderWaypoints();
  waypointNameEl.value = '';
  waypointLatEl.value = '';
  waypointLonEl.value = '';
  missionStatusEl.textContent = 'Waypoint added to this local plan. Save locally to keep the update.';
});

document.querySelector('#save-mission').addEventListener('click', () => {
  const mission = {
    name: missionNameEl.value.trim() || 'Untitled route',
    waypoints,
    savedAt: new Date().toISOString(),
    execution: 'planner-only'
  };
  try {
    localStorage.setItem(missionStorageKey, JSON.stringify(mission));
    missionStatusEl.textContent = `Saved "${mission.name}" in this browser only. It has not been uploaded to the flight controller.`;
  } catch (error) {
    missionStatusEl.textContent = `Could not save this route locally: ${error}`;
  }
});

document.querySelector('#export-mission').addEventListener('click', () => {
  if (waypoints.length === 0) {
    missionStatusEl.textContent = 'Add at least one waypoint before exporting.';
    return;
  }
  const mission = {
    name: missionNameEl.value.trim() || 'Untitled route',
    waypoints,
    exportedAt: new Date().toISOString(),
    execution: 'planner-only'
  };
  const url = URL.createObjectURL(new Blob([JSON.stringify(mission, null, 2)], { type: 'application/json' }));
  const link = document.createElement('a');
  link.href = url;
  link.download = `${mission.name.replace(/[^a-z0-9-_]+/gi, '-').replace(/^-|-$/g, '') || 'mission'}.json`;
  link.click();
  URL.revokeObjectURL(url);
  missionStatusEl.textContent = 'Route exported as JSON. It has not been uploaded to the flight controller.';
});

document.querySelector('#clear-mission').addEventListener('click', () => {
  waypoints = [];
  missionNameEl.value = '';
  try {
    localStorage.removeItem(missionStorageKey);
    renderWaypoints();
    missionStatusEl.textContent = 'Local route cleared.';
  } catch (error) {
    missionStatusEl.textContent = `Route cleared from the page, but browser storage could not be updated: ${error}`;
  }
});

setInterval(() => {
  if (lastTelemetryAt) {
    const ageSeconds = (Date.now() - lastTelemetryAt) / 1000;
    telemetryAgeEl.textContent = `${ageSeconds.toFixed(1)} seconds ago`;
    bridgeSyncEl.textContent = `Last frame ${ageSeconds.toFixed(1)}s ago`;
    if (ageSeconds > 1) {
      telemetryStateEl.textContent = 'STALE TELEMETRY';
      attitudeBadgeEl.textContent = 'STALE';
    }
    updateDriverStatus();
  }
}, 250);

if ('serial' in navigator) {
  navigator.serial.addEventListener('disconnect', () => {
    if (connected) {
      appendLog('USB device disconnected.');
      disconnect(false);
    }
  });
}

window.addEventListener('beforeunload', () => {
  if (connected) {
    sendPacket(0x02).catch(() => {});
  }
});

updateDriverStatus();
resetTelemetryCards();
updateJoystickReadouts();
renderWaypoints();
loadMission();
appendLog('Ready — connect a USB serial device to begin live telemetry.');
