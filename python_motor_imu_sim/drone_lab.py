"""Drone Motor + IMU Engineering Lab.

Local Windows application for simulation, USB telemetry, and TM4C123 control.
The firmware protocol used here is the project protocol:
  control: 0xAA, type, throttle, pitch+127, roll+127, yaw+127, XOR checksum
  telemetry: 0x55, 3 little-endian float angles, 4 uint16 motors, fault,
             accepted throttle, IMU health, flight-task state, cycle count,
             stack high-water mark, XOR checksum, 0x66

This program never sends ARM or DISARM text commands. Arming remains owned by
the board. The application streams control only after the operator presses
START USB CONTROL and displays armed state from telemetry.
"""
from __future__ import annotations

import argparse
import cmath
import csv
import math
import os
import queue
import struct
import threading
import time
import tkinter as tk
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import Callable, Optional

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # Simulation remains usable without pyserial.
    serial = None
    list_ports = None

try:
    import matplotlib
    matplotlib.use("TkAgg")
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    from matplotlib.figure import Figure
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
except ImportError:  # Report a clear message when the GUI is started.
    matplotlib = None


@dataclass
class MotorParameters:
    resistance: float = 1.2
    inductance: float = 0.015
    back_emf: float = 0.08
    torque_constant: float = 0.08
    inertia: float = 0.0025
    friction: float = 0.0008
    voltage: float = 12.0
    load_torque: float = 0.004


@dataclass
class IMUParameters:
    accelerometer_noise: float = 0.025
    gyroscope_noise: float = 0.008
    gyroscope_bias: float = 0.02
    bias_drift: float = 0.0002
    sample_hz: float = 200.0
    gravity: float = 9.80665
    mount_z: float = 0.035


@dataclass
class MotorState:
    current: float = 0.0
    speed: float = 0.0
    position: float = 0.0
    acceleration: float = 0.0
    electromagnetic_torque: float = 0.0


@dataclass
class IMUState:
    accelerometer: tuple[float, float, float] = (0.0, 0.0, 9.80665)
    gyroscope: tuple[float, float, float] = (0.0, 0.0, 0.0)
    bias: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])


@dataclass
class Telemetry:
    timestamp: float
    roll: float
    pitch: float
    yaw: float
    motors: tuple[int, int, int, int]
    fault: int
    accepted_throttle: int
    imu_ok: bool
    flight_status: int
    flight_cycles: int
    flight_stack_high_water: int


class MotorModel:
    """RK4 integration of the DC motor electrical and mechanical equations."""

    def step(self, state: MotorState, p: MotorParameters, dt: float) -> MotorState:
        if min(p.resistance, p.inductance, p.inertia) <= 0:
            raise ValueError("Resistance, inductance, and inertia must be positive")

        def derivative(x: tuple[float, float, float]) -> tuple[float, float, float]:
            current, speed, position = x
            di = (p.voltage - p.resistance * current - p.back_emf * speed) / p.inductance
            dw = (p.torque_constant * current - p.friction * speed - p.load_torque) / p.inertia
            return di, dw, speed

        x = (state.current, state.speed, state.position)
        k1 = derivative(x)
        k2 = derivative(tuple(x[i] + dt * k1[i] / 2 for i in range(3)))
        k3 = derivative(tuple(x[i] + dt * k2[i] / 2 for i in range(3)))
        k4 = derivative(tuple(x[i] + dt * k3[i] for i in range(3)))
        y = tuple(x[i] + dt * (k1[i] + 2*k2[i] + 2*k3[i] + k4[i]) / 6 for i in range(3))
        acceleration = (p.torque_constant * y[0] - p.friction * y[1] - p.load_torque) / p.inertia
        return MotorState(y[0], y[1], y[2], acceleration, p.torque_constant * y[0])


class IMUModel:
    def sample(self, motor: MotorState, p: IMUParameters, state: IMUState, dt: float) -> IMUState:
        c, s = math.cos(motor.position), math.sin(motor.position)
        rx, ry = p.mount_z * 0.0, p.mount_z * 0.0
        tangential = motor.acceleration * p.mount_z
        centripetal = motor.speed * motor.speed * p.mount_z
        ax = c * tangential - s * centripetal
        ay = s * tangential + c * centripetal
        az = p.gravity
        state.bias[2] += p.bias_drift * math.sqrt(max(dt, 1e-9)) * __import__("random").gauss(0, 1)
        state.accelerometer = (
            ax + random_gauss(p.accelerometer_noise),
            ay + random_gauss(p.accelerometer_noise),
            az + random_gauss(p.accelerometer_noise),
        )
        state.gyroscope = (
            random_gauss(p.gyroscope_noise),
            random_gauss(p.gyroscope_noise),
            motor.speed + p.gyroscope_bias + state.bias[2] + random_gauss(p.gyroscope_noise),
        )
        return state


def random_gauss(sigma: float) -> float:
    import random
    return random.gauss(0.0, sigma)


class ComplementaryFilter:
    def __init__(self) -> None:
        self.roll = self.pitch = self.yaw = 0.0

    def update(self, imu: IMUState, alpha: float, dt: float) -> tuple[float, float, float]:
        ax, ay, az = imu.accelerometer
        acc_roll = math.atan2(ay, az)
        acc_pitch = math.atan2(-ax, math.hypot(ay, az))
        gx, gy, gz = imu.gyroscope
        self.roll = alpha * (self.roll + gx * dt) + (1 - alpha) * acc_roll
        self.pitch = alpha * (self.pitch + gy * dt) + (1 - alpha) * acc_pitch
        self.yaw += gz * dt
        return self.roll, self.pitch, self.yaw


class DataLogger:
    def __init__(self, limit: int = 12000) -> None:
        self.limit = limit
        self.rows: list[dict] = []

    def append(self, row: dict) -> None:
        self.rows.append(row)
        if len(self.rows) > self.limit:
            del self.rows[:len(self.rows) - self.limit]

    def export_csv(self, path: str) -> None:
        if not self.rows:
            raise ValueError("No samples have been recorded")
        with open(path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(self.rows[0]))
            writer.writeheader(); writer.writerows(self.rows)

    def export_json(self, path: str) -> None:
        import json
        Path(path).write_text(json.dumps(self.rows, indent=2), encoding="utf-8")


class BoardLink:
    """Threaded USB serial link; no ARM/DISARM commands are sent."""
    def __init__(self, on_telemetry: Callable[[Telemetry], None]) -> None:
        self.on_telemetry = on_telemetry
        self.port = None
        self.connection = None
        self.running = False
        self.reader: Optional[threading.Thread] = None
        self.rx = bytearray()
        self.lock = threading.Lock()
        self.tx_count = 0
        self.last_error = ""
        self.rx_count = 0

    @staticmethod
    def available_ports() -> list[str]:
        if list_ports is None:
            return []
        return sorted(p.device for p in list_ports.comports())

    def connect(self, port: str, baud: int = 115200) -> None:
        if serial is None:
            raise RuntimeError("pyserial is not installed. Run: pip install -r requirements.txt")
        self.disconnect()
        self.connection = serial.Serial(port, baudrate=baud, timeout=0.1, write_timeout=0.5)
        self.port = port; self.running = True; self.rx.clear()
        self.reader = threading.Thread(target=self._read_loop, daemon=True)
        self.reader.start()

    def disconnect(self) -> None:
        self.running = False
        if self.connection is not None:
            try: self.connection.close()
            except Exception: pass
        self.connection = None; self.port = None

    @property
    def connected(self) -> bool:
        return self.connection is not None and self.connection.is_open

    def send_control(self, throttle: int, pitch: int, roll: int, yaw: int) -> bool:
        if not self.connected: return False
        values = [0xAA, 0, clamp_int(throttle, 0, 255), clamp_int(pitch, -127, 127) + 127,
                  clamp_int(roll, -127, 127) + 127, clamp_int(yaw, -127, 127) + 127]
        checksum = 0
        for value in values[1:]: checksum ^= value
        with self.lock:
            try:
                self.connection.write(bytes(values + [checksum])); self.connection.flush(); self.tx_count += 1; self.last_error = ""; return True
            except Exception as exc:
                self.last_error = str(exc); return False

    def _read_loop(self) -> None:
        while self.running and self.connection is not None:
            try:
                chunk = self.connection.read(self.connection.in_waiting or 1)
                if chunk: self.rx.extend(chunk); self._parse_frames()
            except Exception:
                self.running = False
                break

    def _parse_frames(self) -> None:
        while len(self.rx) >= 31:
            try: start = self.rx.index(0x55)
            except ValueError: self.rx.clear(); return
            if start: del self.rx[:start]
            if len(self.rx) < 31: return
            frame = bytes(self.rx[:31]); del self.rx[:31]
            if frame[30] != 0x66 or frame[21] > 6 or frame[23] > 1 or frame[24] > 13: continue
            checksum = 0
            for value in frame[1:29]: checksum ^= value
            if checksum != frame[29]: continue
            roll, pitch, yaw = struct.unpack('<fff', frame[1:13])
            motors = struct.unpack('<HHHH', frame[13:21])
            flight_cycles, flight_stack_high_water = struct.unpack('<HH', frame[25:29])
            self.rx_count += 1; self.on_telemetry(Telemetry(time.time(), roll, pitch, yaw, motors, frame[21], frame[22], frame[23] == 1, frame[24], flight_cycles, flight_stack_high_water))


def clamp_int(value: float, low: int, high: int) -> int:
    return int(max(low, min(high, round(value))))


class DroneLabApp:
    def __init__(self, root: tk.Tk) -> None:
        if matplotlib is None:
            raise RuntimeError("Install dependencies first: pip install -r requirements.txt")
        self.root = root; self.root.title("TM4C123 Motor + IMU Engineering Lab"); self.root.geometry("1600x950")
        self.root.configure(bg="#101522"); self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.motor_params = MotorParameters(); self.imu_params = IMUParameters(); self.alpha = 0.985
        self.motor = MotorState(); self.imu = IMUState(); self.filter = ComplementaryFilter(); self.logger = DataLogger()
        self.running = False; self.paused = False; self.hardware_streaming = False; self.sim_time = 0.0
        self.last_wall = time.perf_counter(); self.last_control = 0.0; self.last_plot = 0.0; self.plot_period = 0.75
        self.board = BoardLink(self._on_telemetry); self.latest_telemetry: Optional[Telemetry] = None
        self.control_values = [0, 0, 0, 0]; self.control_lock = threading.Lock(); self.control_stop = threading.Event(); self.control_thread: Optional[threading.Thread] = None
        self.hardware_history: list[tuple[float, tuple[int, int, int, int]]] = []; self.hardware_lock = threading.Lock(); self.pid_window = None
        self.vars: dict[str, tk.DoubleVar] = {}; self._build_ui(); self._schedule(); self.root.after(100, self.fit_screen)

    def _build_ui(self) -> None:
        style = ttk.Style(); style.theme_use("clam"); style.configure("TFrame", background="#101522"); style.configure("TLabel", background="#101522", foreground="#d7e1f2"); style.configure("TButton", padding=5)
        left = tk.Frame(self.root, bg="#172033", width=310); left.pack(side="left", fill="y", padx=6, pady=6); left.pack_propagate(False)
        tk.Label(left, text="FLIGHT CONTROL LAB", bg="#172033", fg="#46dcec", font=("Segoe UI", 15, "bold")).pack(pady=8)
        self.status = tk.Label(left, text="SIMULATION STOPPED", bg="#172033", fg="#ffbf55", font=("Consolas", 10, "bold")); self.status.pack()
        ttk.Button(left, text="Fit screen", command=self.fit_screen).pack(fill="x", padx=8, pady=3)
        usb = tk.LabelFrame(left, text="USB BOARD", bg="#172033", fg="#87baff"); usb.pack(fill="x", padx=8, pady=8)
        self.port_var = tk.StringVar(); self.port_box = ttk.Combobox(usb, textvariable=self.port_var, state="readonly"); self.port_box.pack(fill="x", padx=5, pady=4)
        ttk.Button(usb, text="Refresh COM ports", command=self.refresh_ports).pack(fill="x", padx=5, pady=2)
        ttk.Button(usb, text="Connect USB", command=self.connect_usb).pack(fill="x", padx=5, pady=2)
        ttk.Button(usb, text="Start USB control", command=self.start_hardware).pack(fill="x", padx=5, pady=2)
        ttk.Button(usb, text="Stop USB control", command=self.stop_hardware).pack(fill="x", padx=5, pady=2)
        self.board_label = tk.Label(usb, text="No board telemetry", bg="#172033", fg="#8ddcff", wraplength=270); self.board_label.pack(pady=5)
        controls = tk.LabelFrame(left, text="SIMULATION PARAMETERS", bg="#172033", fg="#87baff"); controls.pack(fill="both", expand=True, padx=8, pady=4)
        specs = [("Voltage", "voltage", 0, 24), ("Load torque", "load_torque", 0, .05), ("Inertia J", "inertia", .0001, .02), ("Friction B", "friction", 0, .005), ("Resistance R", "resistance", .1, 5), ("Inductance L", "inductance", .001, .1), ("Torque Kt", "torque_constant", .01, .2), ("Back EMF Ke", "back_emf", .01, .2)]
        for label, name, lo, hi in specs: self._add_control(controls, label, name, getattr(self.motor_params, name), lo, hi)
        for label, name, lo, hi, val in [("Accel noise", "acc_noise", 0, .5, self.imu_params.accelerometer_noise), ("Gyro noise", "gyro_noise", 0, .2, self.imu_params.gyroscope_noise), ("Gyro bias", "gyro_bias", 0, .2, self.imu_params.gyroscope_bias), ("IMU Hz", "imu_hz", 20, 1000, self.imu_params.sample_hz), ("Filter alpha", "alpha", .9, .999, self.alpha), ("Simulation speed", "speed", .1, 10, 1.0)]: self._add_control(controls, label, name, val, lo, hi)
        actions = tk.Frame(left, bg="#172033"); actions.pack(fill="x", padx=8, pady=7)
        for index, (text, fn) in enumerate([("Start simulation", self.start), ("Pause", self.pause), ("Resume", self.resume), ("Stop", self.stop), ("Reset", self.reset), ("PID Nyquist", self.show_pid_tuning), ("Export CSV", self.export_csv), ("Export JSON", self.export_json)]): ttk.Button(actions, text=text, command=fn).grid(row=index//4, column=index%4, padx=2, pady=2, sticky="ew")
        for column in range(4): actions.columnconfigure(column, weight=1)
        self.throttle = tk.IntVar(value=0); self.pitch = tk.IntVar(value=0); self.roll = tk.IntVar(value=0); self.yaw = tk.IntVar(value=0)
        joy = tk.LabelFrame(self.root, text="HARDWARE CONTROL (board owns ARM state)", bg="#101522", fg="#87baff"); joy.pack(side="top", fill="x", padx=6, pady=6)
        for label, var, lo, hi in [("Throttle", self.throttle, 0, 255), ("Pitch", self.pitch, -127, 127), ("Roll", self.roll, -127, 127), ("Yaw", self.yaw, -127, 127)]: tk.Scale(joy, label=label, variable=var, from_=lo, to=hi, orient="horizontal", length=170, bg="#101522", fg="white", highlightthickness=0, command=lambda value, name=label.lower(): self._set_control(name, value)).pack(side="left")
        self._build_plots()

    def _add_control(self, parent, label, name, value, lo, hi) -> None:
        row = tk.Frame(parent, bg="#172033"); row.pack(fill="x"); var = tk.DoubleVar(value=value); self.vars[name] = var
        tk.Label(row, text=label, width=12, anchor="w", bg="#172033", fg="#d7e1f2").pack(side="left")
        tk.Scale(row, variable=var, from_=lo, to=hi, resolution=(hi-lo)/300, orient="horizontal", showvalue=False, length=130, bg="#172033", fg="white", highlightthickness=0, command=lambda _ : self.update_parameters()).pack(side="left")
        tk.Entry(row, textvariable=var, width=8, bg="#202b40", fg="white", insertbackground="white").pack(side="right")

    def fit_screen(self) -> None:
        """Fit the dashboard to the current monitor without changing controls."""
        self.root.update_idletasks(); width=self.root.winfo_screenwidth(); height=self.root.winfo_screenheight()
        if os.name == "nt":
            self.root.state("zoomed")
        else:
            self.root.geometry(f"{max(1100,width-40)}x{max(700,height-80)}+10+10")

    def _build_plots(self) -> None:
        self.figure = Figure(figsize=(12, 8), dpi=100, facecolor="#101522"); self.axes = [self.figure.add_subplot(3, 3, i) for i in (1, 2, 4, 5, 6, 7, 8, 9)]; self.ax3d = self.figure.add_subplot(3, 3, 3, projection="3d"); self._style_axes(); self.canvas = FigureCanvasTkAgg(self.figure, self.root); self.canvas.get_tk_widget().pack(side="bottom", fill="both", expand=True, padx=6, pady=6)

    def _style_axes(self) -> None:
        for ax in self.axes + [self.ax3d]:
            ax.set_facecolor("#101522"); ax.tick_params(colors="#d7e1f2", labelsize=8)
            for spine in ax.spines.values(): spine.set_color("#52627c")
            ax.title.set_color("#ffffff"); ax.xaxis.label.set_color("#d7e1f2"); ax.yaxis.label.set_color("#d7e1f2")
        for axis in (self.ax3d.xaxis, self.ax3d.yaxis, self.ax3d.zaxis):
            axis.set_pane_color((0.063, 0.082, 0.133, 1.0)); axis.line.set_color("#52627c"); axis.label.set_color("#d7e1f2")

    def refresh_ports(self) -> None:
        ports = BoardLink.available_ports(); self.port_box["values"] = ports
        if ports: self.port_var.set(ports[0]); self.status.configure(text=f"FOUND {len(ports)} USB PORT(S)", fg="#8ddcff")
        else: self.status.configure(text="NO LOCAL COM PORTS FOUND", fg="#ffbf55")

    def connect_usb(self) -> None:
        if not self.port_var.get(): self.refresh_ports()
        if not self.port_var.get(): messagebox.showerror("USB", "No COM port found. Run this Python program locally on Windows and check the TM4C123 driver."); return
        try: self.board.connect(self.port_var.get()); self.status.configure(text=f"USB CONNECTED {self.port_var.get()}", fg="#66f28e")
        except Exception as exc: messagebox.showerror("USB connection failed", str(exc))

    def start_hardware(self) -> None:
        if not self.board.connected: messagebox.showwarning("USB", "Connect the board first."); return
        self.hardware_streaming = True; self.control_stop.clear(); self.status.configure(text="USB CONTROL STREAMING", fg="#ffbf55")
        if self.control_thread is None or not self.control_thread.is_alive(): self.control_thread=threading.Thread(target=self._control_loop,daemon=True); self.control_thread.start()

    def stop_hardware(self) -> None:
        self.hardware_streaming = False; self.control_stop.set(); self.status.configure(text="USB CONTROL STOPPED; BOARD STATE UNCHANGED", fg="#8ddcff")

    def _set_control(self, name: str, value: str) -> None:
        index={"throttle":0,"pitch":1,"roll":2,"yaw":3}[name]
        with self.control_lock: self.control_values[index]=int(float(value))

    def _control_loop(self) -> None:
        while not self.control_stop.is_set():
            if self.hardware_streaming and self.board.connected:
                with self.control_lock: command=tuple(self.control_values)
                ok=self.board.send_control(*command)
                if not ok: self.root.after(0,lambda: self.status.configure(text="USB TX ERROR",fg="#ff665f"))
            self.control_stop.wait(.05)

    def update_parameters(self) -> None:
        for name in ("voltage", "load_torque", "inertia", "friction", "resistance", "inductance", "torque_constant", "back_emf"): setattr(self.motor_params, name, self.vars[name].get())
        self.imu_params.accelerometer_noise=self.vars["acc_noise"].get(); self.imu_params.gyroscope_noise=self.vars["gyro_noise"].get(); self.imu_params.gyroscope_bias=self.vars["gyro_bias"].get(); self.imu_params.sample_hz=self.vars["imu_hz"].get(); self.alpha=self.vars["alpha"].get()

    def start(self) -> None: self.running=True; self.paused=False; self.status.configure(text="SIMULATION RUNNING", fg="#66f28e")
    def pause(self) -> None: self.paused=True; self.status.configure(text="SIMULATION PAUSED", fg="#ffbf55")
    def resume(self) -> None: self.paused=False; self.running=True; self.status.configure(text="SIMULATION RUNNING", fg="#66f28e")
    def stop(self) -> None: self.running=False; self.paused=False; self.status.configure(text="SIMULATION STOPPED", fg="#ffbf55")
    def reset(self) -> None: self.stop(); self.motor=MotorState(); self.imu=IMUState(); self.filter=ComplementaryFilter(); self.logger=DataLogger(); self.sim_time=0

    def _schedule(self) -> None: self.root.after(50, self._update)
    def _update(self) -> None:
        try:
            if self.running and not self.paused:
                self.update_parameters(); dt=.001; steps=max(1, int(.05*max(.1, self.vars["speed"].get()))); imu_period=1/max(self.imu_params.sample_hz,1)
                for _ in range(steps):
                    self.motor=MotorModel().step(self.motor,self.motor_params,dt); self.sim_time+=dt
                    if (self.sim_time % imu_period) < dt: self.imu=IMUModel().sample(self.motor,self.imu_params,self.imu,dt); estimate=self.filter.update(self.imu,self.alpha,imu_period)
                    else: estimate=(self.filter.roll,self.filter.pitch,self.filter.yaw)
                    self.logger.append({"time":self.sim_time,"speed":self.motor.speed,"position":self.motor.position,"current":self.motor.current,"torque":self.motor.electromagnetic_torque,"acceleration":self.motor.acceleration,"acc_x":self.imu.accelerometer[0],"acc_y":self.imu.accelerometer[1],"acc_z":self.imu.accelerometer[2],"gyro_x":self.imu.gyroscope[0],"gyro_y":self.imu.gyroscope[1],"gyro_z":self.imu.gyroscope[2],"est_roll":estimate[0],"est_pitch":estimate[1],"est_yaw":estimate[2]})
                now=time.perf_counter()
                if now-self.last_plot >= self.plot_period: self._plot(); self.last_plot=now
            # Hardware control is sent by _control_loop, independent of plots.
        except Exception as exc:
            self.status.configure(text="UPDATE ERROR: " + str(exc)[:45], fg="#ff665f")
        finally:
            self._schedule()

    def _send_control(self) -> None:
        ok=self.board.send_control(self.throttle.get(),self.pitch.get(),self.roll.get(),self.yaw.get())
        if not ok and self.board.last_error: self.status.configure(text="USB TX ERROR", fg="#ff665f")

    def _on_telemetry(self, msg: Telemetry) -> None:
        self.latest_telemetry=msg
        with self.hardware_lock:
            self.hardware_history.append((time.time(),msg.motors)); del self.hardware_history[:-600]
        faults={0:"DISARMED / OK",1:"ARMED OK",2:"PIR MOTION",3:"LOW BATTERY",4:"RC TIMEOUT",5:"IMU FAILURE",6:"CONTROL MATH"}; health=faults.get(msg.fault,f"UNKNOWN FAULT {msg.fault}"); color="#ffbf55" if msg.fault==1 else ("#66f28e" if msg.fault==0 else "#ff665f")
        imu_state = "IMU OK" if msg.imu_ok else "IMU FAILED"
        flight_states = ("STARTING", "IMU READ FAILED", "IDLE/ZERO THROTTLE", "LEGACY MIXER STATUS", "MOTOR CHECK", "STATE UPDATE LOCK FAILED", "MIXER COMMIT VERIFIED", "MIXER RESULT ZERO", "MOTOR STATE READBACK MISMATCH", "TELEMETRY SNAPSHOT ZERO", "NON-FINITE PID STATE", "NON-FINITE CONTROL INPUT", "NON-FINITE PID OUTPUT", "NON-FINITE MIXER OUTPUT")
        flight_state = flight_states[msg.flight_status]
        self.root.after(0,lambda: self.board_label.configure(text=f"{health} · {imu_state}\nAccepted throttle {msg.accepted_throttle}\nFlight {flight_state} · cycles {msg.flight_cycles} · min stack {msg.flight_stack_high_water} words\nR {math.degrees(msg.roll):.1f}°  P {math.degrees(msg.pitch):.1f}°  Y {math.degrees(msg.yaw):.1f}°\nM {msg.motors[0]} {msg.motors[1]} {msg.motors[2]} {msg.motors[3]} | TX {self.board.tx_count} RX {self.board.rx_count}",fg=color))

    def _plot(self) -> None:
        if not self.logger.rows: return
        rows=self.logger.rows[-250:]; t=[r["time"] for r in rows]
        specs=[("speed","Motor speed (rad/s)"),("position","Position (rad)"),("current","Current (A)"),("torque","EM torque (N.m)"),("acceleration","Angular acceleration"),("acc_x","Accelerometer"),("gyro_z","Gyroscope Z"),("est_yaw","Estimated yaw")]
        for ax,(key,label) in zip(self.axes,specs): ax.clear(); ax.set_facecolor("#101522"); ax.plot(t,[r[key] for r in rows],color="#46dcec",linewidth=1.3); ax.set_title(label,color="white",fontsize=9); ax.tick_params(colors="#d7e1f2"); ax.grid(True,color="#52627c",alpha=.35)
        with self.hardware_lock: hw=list(self.hardware_history)
        if hw:
            ax=self.axes[2]; ax.clear(); base=hw[0][0]; ht=[x[0]-base for x in hw]
            for m in range(4): ax.plot(ht,[x[1][m] for x in hw],linewidth=1.1,label=f"M{m+1}")
            ax.set_facecolor("#101522"); ax.set_title("REAL BOARD MOTOR PWM",color="white",fontsize=9); ax.tick_params(colors="#d7e1f2"); ax.grid(True,color="#52627c",alpha=.35); ax.legend(fontsize=7,labelcolor="white",facecolor="#172033")
        self.ax3d.clear(); self.ax3d.set_facecolor("#101522"); self.ax3d.set_xlim(-1,1); self.ax3d.set_ylim(-1,1); self.ax3d.set_zlim(-.3,.3); theta=self.motor.position; c,s=math.cos(theta),math.sin(theta); self.ax3d.plot([-.8*c,.8*c],[-.8*s,.8*s],[0,0],color="#46dcec",linewidth=5); self.ax3d.scatter([0],[0],[0],color="#ffbf55",s=100); self.ax3d.set_title("Live rotating motor / IMU frame",color="white",fontsize=9); self.ax3d.tick_params(colors="#d7e1f2"); self.canvas.draw_idle()

    def show_pid_tuning(self) -> None:
        if self.pid_window is not None and self.pid_window.winfo_exists(): self.pid_window.lift(); return
        self.pid_window=tk.Toplevel(self.root); self.pid_window.title("PID Stability / Nyquist Tuning"); self.pid_window.geometry("1100x700"); self.pid_window.configure(bg="#101522")
        controls=tk.Frame(self.pid_window,bg="#172033"); controls.pack(side="left",fill="y",padx=6,pady=6)
        pid_vars={name:tk.DoubleVar(value=value) for name,value in (("Kp",1.0),("Ki",0.4),("Kd",0.02))}
        for name,var in pid_vars.items(): tk.Label(controls,text=name,bg="#172033",fg="white").pack(pady=(12,0)); tk.Entry(controls,textvariable=var,bg="#202b40",fg="white",insertbackground="white",width=10).pack()
        figure=Figure(figsize=(9,6),dpi=100,facecolor="#101522"); nyq=figure.add_subplot(1,2,1); step=figure.add_subplot(1,2,2); canvas=FigureCanvasTkAgg(figure,self.pid_window); canvas.get_tk_widget().pack(side="right",fill="both",expand=True)
        stability=tk.Label(controls,text="Press Check stability",bg="#172033",fg="#ffbf55",justify="left"); stability.pack(padx=8,pady=8)
        def refresh() -> None:
            kp,ki,kd=(var.get() for var in pid_vars.values()); w,ol=self._open_loop(kp,ki,kd); nyq.clear(); nyq.set_facecolor("#101522"); nyq.plot([z.real for z in ol],[z.imag for z in ol],color="#46dcec",label="ω increasing"); nyq.plot([z.real for z in ol],[ -z.imag for z in ol],color="#46dcec",alpha=.45); nyq.scatter([-1],[0],color="#ff665f",s=45,label="-1 + 0j stability point"); nyq.axhline(0,color="#52627c"); nyq.axvline(0,color="#52627c"); nyq.grid(True,color="#52627c",alpha=.35); nyq.set_title("Nyquist open loop",color="white"); nyq.set_xlabel("Real",color="white"); nyq.set_ylabel("Imaginary",color="white"); nyq.tick_params(colors="white"); nyq.legend(fontsize=8,labelcolor="white",facecolor="#172033")
            st,sv=self._pid_step(kp,ki,kd); step.clear(); step.set_facecolor("#101522"); step.plot(st,sv,color="#ffbf55",label="closed-loop speed"); step.axhline(1,color="#46dcec",linestyle="--",label="target"); step.grid(True,color="#52627c",alpha=.35); step.set_title("PID closed-loop response",color="white"); step.set_xlabel("Time (s)",color="white"); step.set_ylabel("Speed (rad/s)",color="white"); step.tick_params(colors="white"); step.legend(fontsize=8,labelcolor="white",facecolor="#172033"); canvas.draw_idle()
        def check_stability() -> None:
            kp,ki,kd=(var.get() for var in pid_vars.values()); w,ol=self._open_loop(kp,ki,kd); distance,crossover,phase_margin,gain_margin=self._nyquist_metrics(w,ol); stable=distance>.15 and phase_margin>0 and gain_margin>0; stability.configure(text=("STABLE\n" if stable else "MARGIN LOW / TUNE\n")+f"distance {distance:.3f}\nphase margin {phase_margin:.1f}°\ngain margin {gain_margin:.1f} dB",fg="#66f28e" if stable else "#ffbf55")
        ttk.Button(controls,text="Update graph",command=refresh).pack(pady=8); ttk.Button(controls,text="Check stability",command=check_stability).pack(pady=4); tk.Label(controls,text="Stable tuning target:\nkeep Nyquist away from\n-1 + 0j and avoid\nexcessive overshoot.",bg="#172033",fg="#d7e1f2",justify="left").pack(padx=8); refresh()

    def _open_loop(self,kp:float,ki:float,kd:float) -> tuple[list[float],list[complex]]:
        frequencies=[10**(-2+i*4/399) for i in range(400)]; result=[]; p=self.motor_params
        for freq in frequencies:
            s=1j*2*math.pi*freq; plant=p.torque_constant/((p.inductance*s+p.resistance)*(p.inertia*s+p.friction)+p.back_emf*p.torque_constant); controller=kp+ki/s+kd*s/(1+s/(2*math.pi*100)); result.append(controller*plant)
        return frequencies,result

    def _nyquist_metrics(self,w:list[float],ol:list[complex]) -> tuple[float,float,float,float]:
        distance=min(abs(z+1) for z in ol); magnitudes=[abs(z) for z in ol]; gain_index=min(range(len(magnitudes)),key=lambda i:abs(magnitudes[i]-1)); phase_margin=180+math.degrees(cmath.phase(ol[gain_index])); phase_index=min(range(len(ol)),key=lambda i:abs(cmath.phase(ol[i])+math.pi)); gain_margin=20*math.log10(max(1e-12,1/abs(ol[phase_index]))); return distance,w[gain_index],phase_margin,gain_margin

    def _pid_step(self,kp:float,ki:float,kd:float) -> tuple[list[float],list[float]]:
        state=MotorState(); previous=0.0; integral=0.0; ts=[]; ys=[]; dt=.001
        for i in range(5000):
            error=1.0-state.speed; integral=max(-20,min(20,integral+error*dt)); derivative=(error-previous)/dt; control=max(-24,min(24,kp*error+ki*integral+kd*derivative)); state=MotorModel().step(state,replace(self.motor_params,voltage=control),dt); previous=error
            if i%10==0: ts.append(i*dt); ys.append(state.speed)
        return ts,ys

    def export_csv(self) -> None:
        path=filedialog.asksaveasfilename(defaultextension=".csv",filetypes=[("CSV","*.csv")]);
        if path: self.logger.export_csv(path)
    def export_json(self) -> None:
        path=filedialog.asksaveasfilename(defaultextension=".json",filetypes=[("JSON","*.json")]);
        if path: self.logger.export_json(path)
    def close(self) -> None:
        self.hardware_streaming=False; self.control_stop.set(); self.board.disconnect(); self.root.destroy()


def main() -> None:
    parser=argparse.ArgumentParser(description="TM4C123 motor/IMU simulation and USB control lab")
    parser.add_argument("--list-ports",action="store_true",help="list local serial ports and exit")
    parser.add_argument("--port",help="preselect a local COM port")
    args=parser.parse_args()
    if args.list_ports:
        print("\\n".join(BoardLink.available_ports()) or "No serial ports found"); return
    root=tk.Tk(); app=DroneLabApp(root)
    app.refresh_ports()
    if args.port and args.port in app.port_box["values"]: app.port_var.set(args.port)
    root.mainloop()


if __name__ == "__main__": main()
