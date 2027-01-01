#!/usr/bin/env python3
"""
Robot Tuning GUI - Real-time monitoring and parameter adjustment
for self-balancing robot
"""

import tkinter as tk
from tkinter import ttk, messagebox
import serial
import serial.tools.list_ports
from serial import SerialException
import threading
import re
import time
from collections import deque
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.animation import FuncAnimation
from datetime import datetime
import os

from fast_recording import RecordingReceiver
from teensy_comms import enumerate_serial_devices

# Constants
DEFAULT_BAUD = 2000000
MAX_PLOT_POINTS = 200
UPDATE_INTERVAL_MS = 50  # GUI update rate (20 Hz)
PLOT_UPDATE_INTERVAL_MS = 200  # Matplotlib redraw rate (5 Hz)

class SerialReader:
    """Thread-safe serial communication handler"""
    def __init__(self, log_dir=None, debug=True):
        self.ser = None
        self.running = False
        self.thread = None
        self.lock = threading.Lock()
        self.log_dir = log_dir or "logs"  # Default to "logs" in current directory
        self.recording = RecordingReceiver(self.log_dir)
        self.debug = debug
        self.debug_log_file = None
        self._init_debug_log()
        
        # Data storage
        self.imu_data = {
            'roll': 0.0,
            'pitch': 0.0,
            'yaw': 0.0,
            'angle_input': 0.0,  # EMA-filtered roll fed to balancePID (AI:)
            'position': 0.0,
            'velocity_setpoint': 0.0,
            'velocity_actual': 0.0,
            'current': 0.0,
            'roll_pid_output': 0.0,  # Roll PID output (before yaw correction)
            'yaw_pid_output': 0.0,  # Yaw PID output
            'left_motor_current': 0.0,  # Final left motor current (after yaw correction)
            'right_motor_current': 0.0,  # Final right motor current (after yaw correction)
            'gyro_rate': 0.0,
            'balance_status': 'UNKNOWN',
            'logging': 'OFF'
        }
        
        self.comm_stats = {
            'imu_success': 0,
            'imu_fail': 0,
            'imu_rate': 0.0,
            'vesc_success': 0,
            'vesc_fail': 0,
            'vesc_rate': 0.0,
            'imu_hz': 0.0,
            'vesc_hz': 0.0
        }
        
        self.tuning_values = {
            # Cascaded PID (for original firmware)
            'Kp_angle': 8.0,
            'Ki_angle': 0.2,
            'Kd_angle': 0.4,
            'Kp_vel': 0.1,  # Start conservative for Phase 1
            'Ki_vel': 0.0,
            'Kd_vel': 0.0,
            'Kp_position': 0.0,
            # Single-loop PID (for clean firmware)
            'Kp': 2.0,
            'Ki': 0.0,
            'Kd': 0.3,
            'angle_filter_alpha': 0.3,
            # Yaw PID (rotation control)
            'Kp_yaw': 0.5,
            'Ki_yaw': 0.0,
            'Kd_yaw': 0.1,
            'yaw_control_enabled': True,
            # Common parameters
            'angle_setpoint': 0.0,
            'max_current': 6.0,
            'deadband': 0.0,
            'velocity_damping': 0.0,
            'drive_offset': 0.0,
            # Velocity control (Phase 1)
            'velocity_setpoint': 0.0,  # Target velocity in m/s
            'use_vel_loop': False,   # Velocity loop ON/OFF (cascaded mode)
            'motor_output_enabled': None,  # UNKNOWN until authoritative firmware status arrives
            'fine_adjust': False,  # When True, firmware uses smaller step sizes for live param keys
            'wobble_filter': None,  # None until firmware reports it
            'shake_filter': None,   # None until firmware reports it
            'shake_filter_hz': None,  # From the reply to 'q'
            'dither_amp': None,    # Amps; 0 = off, None until firmware reports it
            'imu_bus': None,       # Latest "I2C:" health line as a dict
            'wheels': None         # Latest "WHEELS:" line as a dict
        }
        
        # Control direction state
        self.roll_sign_inverted = False
        self.motor_directions_swapped = True
        # Latest containment / IMU_DIAG readout (updated only on non-R: event lines)
        self.last_safety_event = ""
        self.last_imu_diag = ""
        
        # Plot data (circular buffers)
        self.plot_data = {
            'roll': deque(maxlen=MAX_PLOT_POINTS),
            'pitch': deque(maxlen=MAX_PLOT_POINTS),
            'current': deque(maxlen=MAX_PLOT_POINTS),
            'time': deque(maxlen=MAX_PLOT_POINTS)
        }
        
        self.start_time = time.time()
        self.last_data_time = 0
        self.connected = False
        
        # Logging
        self.log_file = None
        self.log_enabled = True  # Enable logging by default
        self.log_filename = None
    
    def _init_debug_log(self):
        """Initialize debug log file"""
        if not self.debug:
            return
        
        try:
            # Create logs directory if it doesn't exist
            if not os.path.exists(self.log_dir):
                os.makedirs(self.log_dir)
            
            # Generate timestamped debug log filename
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            debug_log_path = os.path.join(self.log_dir, f"gui_debug_{timestamp}.log")
            
            self.debug_log_file = open(debug_log_path, 'w', encoding='utf-8')
            self.debug_log_file.write(f"# GUI Debug Log - Started: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
            self.debug_log_file.write("# This log tracks all serial operations, errors, and state changes\n")
            self.debug_log_file.write("# " + "="*70 + "\n\n")
            self.debug_log_file.flush()
            self._debug_log("DEBUG LOG INITIALIZED")
            print(f"Debug log created: {debug_log_path}")
        except Exception as e:
            print(f"Warning: Could not create debug log: {e}")
            self.debug_log_file = None
    
    def _debug_log(self, message, level="INFO"):
        """Write to debug log file. Avoid flush-on-every-line — that stalls the reader thread."""
        if self.debug_log_file:
            try:
                timestamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                self.debug_log_file.write(f"[{timestamp}] [{level}] {message}\n")
                if level in ("ERROR", "WARNING"):
                    self.debug_log_file.flush()
            except Exception:
                pass
        if level in ["ERROR", "WARNING"]:
            print(f"[{level}] {message}")
        
    def find_devices(self):
        """Find available serial devices; Teensy / USB ACM ranked first."""
        devices, device_info = enumerate_serial_devices()
        self.device_info = device_info
        return devices
    
    def connect(self, device):
        """Connect to serial device"""
        self._debug_log(f"Attempting to connect to {device}")
        try:
            self._debug_log(f"Opening serial connection: {device} @ {DEFAULT_BAUD} baud")
            # Avoid DTR/RTS toggle on open — that resets Teensy and causes multi-second
            # "No Data" while setup() re-runs (IMU init, etc.).
            self.ser = serial.Serial()
            self.ser.port = device
            self.ser.baudrate = DEFAULT_BAUD
            self.ser.timeout = 0.1
            self.ser.dsrdtr = False
            self.ser.rtscts = False
            try:
                self.ser.exclusive = True
            except Exception:
                pass
            try:
                self.ser.setDTR(False)
                self.ser.setRTS(False)
            except Exception:
                pass
            self.ser.open()
            try:
                self.ser.setDTR(False)
                self.ser.setRTS(False)
            except Exception:
                pass
            self._debug_log(f"Serial port opened successfully. Port: {self.ser.port}, Baud: {self.ser.baudrate}")

            # Discard any stale TX backlog the OS buffered before we attached.
            time.sleep(0.05)
            try:
                self.ser.reset_input_buffer()
                self.ser.reset_output_buffer()
            except Exception:
                pass
            
            self.connected = True
            self.running = True
            self.start_time = time.time()
            self.last_data_time = 0
            self._debug_log("Connection state set: connected=True, running=True")
            
            # Open log file if logging is enabled
            if self.log_enabled:
                self._open_log_file()
            
            self._debug_log("Starting read thread")
            self.thread = threading.Thread(target=self._read_loop, daemon=True)
            self.thread.start()
            self._debug_log("Read thread started successfully")
            
            # Handshake is done by GUI.toggle_connection (! then @). Do not sync here.
            return True
        except SerialException as e:
            self._debug_log(f"SerialException during connect: {e}", "ERROR")
            error_msg = f"Serial connection failed:\n{str(e)}\n\n"
            if "Permission denied" in str(e) or "Access denied" in str(e):
                error_msg += "Port is locked by another program.\nClose Arduino IDE, minicom, or other serial programs."
            else:
                error_msg += "Check:\n• Device is connected\n• Correct port selected\n• No other programs using port"
            if hasattr(self, 'gui'):
                messagebox.showerror("Connection Error", error_msg)
            else:
                print(f"Connection Error: {error_msg}")
            return False
        except Exception as e:
            self._debug_log(f"Exception during connect: {type(e).__name__}: {e}", "ERROR")
            import traceback
            self._debug_log(f"Traceback: {traceback.format_exc()}", "ERROR")
            error_msg = f"Failed to connect:\n{str(e)}"
            if hasattr(self, 'gui'):
                messagebox.showerror("Connection Error", error_msg)
            else:
                print(f"Connection Error: {error_msg}")
            return False
    
    def _open_log_file(self):
        """Open a timestamped log file"""
        if self.log_file is not None:
            return  # Already open
        
        # Create logs directory if it doesn't exist
        if not os.path.exists(self.log_dir):
            os.makedirs(self.log_dir)
        
        # Generate timestamped filename
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.log_filename = os.path.join(self.log_dir, f"robot_log_{timestamp}.txt")
        
        try:
            self.log_file = open(self.log_filename, 'w', encoding='utf-8')
            # Write header
            self.log_file.write(f"# Robot Serial Log - Started: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
            self.log_file.write(f"# Device: {self.ser.port if self.ser else 'Unknown'}\n")
            self.log_file.write(f"# Baud Rate: {DEFAULT_BAUD}\n")
            self.log_file.write("#\n")
            self.log_file.write("# Data Format:\n")
            self.log_file.write("#   R:Roll(°), P:Pitch(°), Y:Yaw(°), AI:FilteredAngle(°), Err:RollError(°), YawErr:YawError(°),\n")
            self.log_file.write("#   RollOut:RollPID_Output(A), YawOut:YawPID_Output(A), Left/Right: computed demand(A),\n")
            self.log_file.write("#   Setpt:Setpoint(°), Mode:ControlMode, Yaw:YawControl, Log:LoggingStatus, Seq, Ms, LoopUs, MaxLoopUs\n")
            self.log_file.write("#\n")
            self.log_file.write("# Motor Commands & Containment Diagnostics:\n")
            self.log_file.write("#   Left/Right in R: lines are COMPUTED current demands, NOT measured VESC motor current.\n")
            self.log_file.write("#   Lines with 'IMU_DIAG:' are passive post-stop snapshots (int/sda/scl/ages/bootRst/txL/txR).\n")
            self.log_file.write("#   Lines with '>>> COMMAND:' show commands sent from GUI (#ARM, #DISARM, #CLEAR, #KILL, tuning keys).\n")
            self.log_file.write("#\n")
            self.log_file.write("# " + "="*70 + "\n\n")
            self.log_file.flush()
        except Exception as e:
            print(f"Warning: Could not open log file: {e}")
            self.log_file = None
    
    def _close_log_file(self):
        """Close the log file"""
        if self.log_file:
            try:
                self.log_file.write(f"\n# Log ended: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
                self.log_file.close()
            except:
                pass
            self.log_file = None
            self.log_filename = None
    
    def disconnect(self):
        """Disconnect from serial device"""
        self._debug_log("Disconnect called")
        self.running = False
        self._debug_log("Set running=False")
        
        # Wait for thread to finish (with timeout)
        if self.thread:
            self._debug_log("Waiting for read thread to finish...")
            self.thread.join(timeout=2.0)
            if self.thread.is_alive():
                self._debug_log("WARNING: Read thread did not terminate cleanly", "WARNING")
            else:
                self._debug_log("Read thread terminated successfully")
        
        # Close serial port
        if self.ser:
            try:
                if self.ser.is_open:
                    self._debug_log(f"Closing serial port: {self.ser.port}")
                    self.ser.close()
                    self._debug_log("Serial port closed")
                else:
                    self._debug_log("Serial port already closed")
            except Exception as e:
                self._debug_log(f"Error closing serial port: {e}", "ERROR")
            finally:
                self.ser = None
                self._debug_log("Serial object set to None")
        
        self.connected = False
        self._debug_log("Set connected=False")
        
        # Close log file
        self._close_log_file()
        
        # Close debug log
        if self.debug_log_file:
            try:
                self._debug_log("Closing debug log")
                self.debug_log_file.write(f"\n# Debug log ended: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
                self.debug_log_file.close()
            except:
                pass
            self.debug_log_file = None
    
    def toggle_logging(self):
        """Toggle logging on/off"""
        self.log_enabled = not self.log_enabled
        if self.log_enabled and self.connected and self.log_file is None:
            self._open_log_file()
        elif not self.log_enabled:
            self._close_log_file()
        return self.log_enabled
    
    def get_log_filename(self):
        """Get current log filename"""
        return self.log_filename
    
    def send_command(self, cmd):
        """Send command to robot and log it"""
        if self.ser and self.ser.is_open:
            try:
                self.ser.write(cmd.encode())
                self.ser.flush()
                
                # Log command sent to robot
                if self.log_file and self.log_enabled:
                    try:
                        timestamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                        cmd_name = self._get_command_name(cmd)
                        cmd_disp = cmd.strip()
                        self.log_file.write(f"[{timestamp}] >>> COMMAND: {cmd_name} (cmd: '{cmd_disp}')\n")
                        self.log_file.flush()
                    except:
                        pass
                
                return True
            except:
                return False
        return False
    
    def _get_command_name(self, cmd):
        """Get human-readable name for command - matches firmware exactly"""
        cmd_names = {
            # Angle PID Tuning
            'p': 'Decrease Angle Kp', 'P': 'Increase Angle Kp',
            'i': 'Decrease Angle Ki', 'I': 'Increase Angle Ki',
            'j': 'Decrease Angle Kd', 'D': 'Increase Angle Kd',
            # Velocity Control (Phase 1 Cascaded)
            'v': 'Toggle Velocity Loop ON/OFF',
            '6': 'Decrease Velocity Setpoint',
            'V': 'Increase Velocity Setpoint',
            '0': 'Stop Velocity (set to 0.0)',
            # Velocity PID Tuning (PI only - Kd always 0)
            'w': 'Decrease Velocity Kp', 'W': 'Increase Velocity Kp',
            'e': 'Decrease Velocity Ki', 'E': 'Increase Velocity Ki',
            'r': 'Velocity Kd (disabled - PI only)', 'R': 'Velocity Kd (disabled - PI only)',
            # Motor settings
            'm': 'Decrease Max Current', 'M': 'Increase Max Current',
            'z': 'Decrease Angle Setpoint', 'Z': 'Increase Angle Setpoint',
            # Save/Load Settings
            'k': 'Save Settings', 'K': 'Save Settings',
            'g': 'Load Settings', 'G': 'Load Settings',
            # Yaw PID Tuning
            'y': 'Decrease Yaw Kp', 'Y': 'Increase Yaw Kp',
            'u': 'Decrease Yaw Ki', 'U': 'Increase Yaw Ki',
            'h': 'Decrease Yaw Kd', 'H': 'Increase Yaw Kd',
            'f': 'Toggle Yaw Control', 'F': 'Toggle Yaw Control',
            # Other controls
            '7': 'Toggle Dither',
            'n': 'Toggle Wobble Filter',
            'q': 'Check Shake Filter',
            '1': 'Load Gain Set A',
            '3': 'Load Gain Set C',
            '4': 'Toggle Position Hold',
            '8': 'Switch IMU Bus Speed (100/400 kHz)',
            '9': 'Toggle Wheel Match',
            '5': 'Forget Wheel Match',
            'd': 'Toggle Diagnostic Mode',
            'o': 'Disarm Motor Output (o - disarm only)', 'O': 'Disarm Motor Output (o - disarm only)',
            '#ARM': 'Arm Motor Output (#ARM)', '#ARM\n': 'Arm Motor Output (#ARM)',
            '#DISARM': 'Disarm Motor Output (#DISARM)', '#DISARM\n': 'Disarm Motor Output (#DISARM)',
            '#CLEAR': 'Clear Fault Latches (#CLEAR)', '#CLEAR\n': 'Clear Fault Latches (#CLEAR)',
            '#REC_HOLD\n': 'Keep Last 20 s of 500 Hz Recording',
            '#REC_GET\n': 'Download 500 Hz Recording',
            '#REC_CLEAR\n': 'Discard 500 Hz Recording',
            '#KILL': 'Remote Kill Latch (#KILL)', '#KILL\n': 'Remote Kill Latch (#KILL)',
            't': 'Toggle Fine Adjust', 'T': 'Toggle Fine Adjust',
            'x': 'Show All Tuning Values', 'X': 'Show All Tuning Values',
            '@': 'Sync GUI with firmware parameters',
            '!': 'Force data stream ON',
            ' ': 'Toggle Data Stream',
            'l': 'Start Logging', 'L': 'Start Logging',
            's': 'Stop Logging', 'S': 'Stop Logging',
            'b': 'Download Log Data', 'B': 'Download Log Data',  # When logging enabled (changed from w/W to avoid conflict)
            'c': 'Clear Log Buffer', 'C': 'Clear Log Buffer',
        }
        return cmd_names.get(cmd, f"Unknown command: '{cmd}'")
    
    def _read_loop(self):
        """Main serial reading loop (runs in separate thread).

        The reader thread only parses and updates shared state. It never calls
        Tk, so rendering cannot throttle USB ingestion.
        """
        self._debug_log("Read loop started")
        buffer = ""
        hard_errors = 0
        max_hard_errors = 20
        last_data_time = time.time()
        last_flush_time = time.time()
        last_health_log = 0.0
        bytes_read_total = 0

        while self.running:
            try:
                if not self.ser or not self.ser.is_open:
                    self._debug_log("Serial port gone, exiting read loop", "ERROR")
                    if self.running:
                        self.connected = False
                    break

                try:
                    waiting = self.ser.in_waiting
                except (SerialException, OSError) as e:
                    hard_errors += 1
                    self._debug_log(f"in_waiting error #{hard_errors}: {e}", "ERROR")
                    if hard_errors >= max_hard_errors:
                        self.connected = False
                        break
                    time.sleep(0.05)
                    continue

                if waiting <= 0:
                    now = time.time()
                    if now - last_data_time > 5.0 and now - last_health_log > 5.0:
                        self._debug_log(
                            f"No data received for {now - last_data_time:.1f} seconds",
                            "WARNING",
                        )
                        last_health_log = now
                    time.sleep(0.005)
                    continue

                try:
                    raw_data = self.ser.read(waiting)
                except SerialException as e:
                    hard_errors += 1
                    self._debug_log(f"SerialException #{hard_errors}: {e}", "ERROR")
                    if hard_errors >= max_hard_errors:
                        self.connected = False
                        break
                    time.sleep(0.05)
                    continue
                except OSError as e:
                    hard_errors += 1
                    self._debug_log(f"OSError #{hard_errors}: {e}", "ERROR")
                    if hard_errors >= max_hard_errors:
                        self.connected = False
                        break
                    time.sleep(0.05)
                    continue

                if not raw_data:
                    now = time.time()
                    if now - last_data_time > 5.0 and now - last_health_log > 5.0:
                        self._debug_log(
                            f"No data received for {now - last_data_time:.1f} seconds",
                            "WARNING",
                        )
                        last_health_log = now
                    continue

                hard_errors = 0
                last_data_time = time.time()
                bytes_read_total += len(raw_data)
                buffer += raw_data.decode('utf-8', errors='ignore')

                now = time.time()
                if now - last_health_log > 2.0:
                    self._debug_log(
                        f"Read healthy: +{len(raw_data)}B total={bytes_read_total}B "
                        f"buf={len(buffer)}B"
                    )
                    last_health_log = now

                while '\n' in buffer:
                    line, buffer = buffer.split('\n', 1)
                    line = line.strip()
                    if not line:
                        continue
                    if self.recording.feed(line):
                        continue  # bulk 500 Hz data goes to its own CSV
                    if self.log_file and self.log_enabled:
                        try:
                            timestamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                            self.log_file.write(f"[{timestamp}] {line}\n")
                        except Exception as e:
                            print(f"Log write error: {e}")
                    self._process_line(line)

                # Flush robot log occasionally (not per-line) so we don't stall drain.
                if self.log_file and self.log_enabled and (time.time() - last_flush_time) >= 0.25:
                    try:
                        self.log_file.flush()
                    except Exception:
                        pass
                    last_flush_time = time.time()

            except Exception as e:
                hard_errors += 1
                self._debug_log(
                    f"Unexpected exception #{hard_errors}: {type(e).__name__}: {e}",
                    "ERROR",
                )
                if hard_errors >= max_hard_errors:
                    self.connected = False
                    break
                time.sleep(0.05)

        if self.log_file:
            try:
                self.log_file.flush()
            except Exception:
                pass
        self._debug_log("Read loop exited")

    def _process_line(self, line):
        """Process a line of serial data"""
        shake = re.search(r'Shake Filter: always ON \((\d+) Hz', line)
        if shake:
            with self.lock:
                self.tuning_values['shake_filter_hz'] = int(shake.group(1))
        # Initialize dictionaries for updates (do this first!)
        tuning_updates = {}
        comm_updates = {}
        imu_update = None
        mode_str = None
        
        # Check for SYNC line (firmware parameter sync on connect)
        # Format: SYNC:Kp=1.50,Ki=0.00,Kd=0.03,Kp_vel=1.00,...
        if line.startswith('SYNC:'):
            self._parse_sync_data(line)
            return  # SYNC line is fully processed, no need for further parsing

        # Per-second effective gains (firmware GAINS: line)
        if line.startswith('GAINS:'):
            self._parse_gains_data(line)
            return

        # Per-second IMU bus health (firmware I2C: line)
        if line.startswith('I2C:'):
            self._parse_i2c_data(line)
            return
        if line.startswith('WHEELS:'):
            self._parse_wheels_data(line)
            return
        
        # Do regex parsing OUTSIDE the lock to minimize lock time
        # Parse IMU data - support multiple formats:
        # Current cascaded (4-8+): R:...,Y:...,AI:...,Err:...,Vel:...,RawVel:...,...,Log:...,GyroRate:...
        # Older cascaded: R:...,Y:...,Err:... (no AI) / without RawVel / Pos+VelAct
        # Single-loop: R:...,Err:...,Curr:...,Setpt:...
        
        # Current firmware stream: optional AI after Y, RawVel present, optional GyroRate at end.
        # Groups: 1R 2P 3Y 4AI? 5Err 6YawErr 7Vel 8RawVel 9VelSet 10VelPID
        #         11RollOut 12YawOut 13Left 14Right 15Setpt 16Mode 17Yaw 18Log 19GyroRate?
        match = re.search(
            r'R:([-\d.]+),P:([-\d.]+),Y:([-\d.]+)'
            r'(?:,AI:([-\d.]+))?'
            r',Err:([-\d.]+),YawErr:([-\d.]+),'
            r'Vel:([-\d.]+),RawVel:([-\d.]+),VelSet:([-\d.]+),VelPID:([-\d.]+),'
            r'RollOut:([-\d.]+),YawOut:([-\d.]+),'
            r'Left:([-\d.]+),Right:([-\d.]+),'
            r'Setpt:([-\d.]+),Mode:(\w+),Yaw:(\w+),Log:(\w+)'
            r'(?:,GyroRate:([-\d.]+))?'
            r'(?:.*?,Arm:([01]))?',
            line
        )
        if match:
            imu_update = {
                'roll': float(match.group(1)),
                'pitch': float(match.group(2)),
                'yaw': float(match.group(3)),
                'angle_input': float(match.group(4)) if match.group(4) is not None else float(match.group(1)),
                'position': 0.0,
                'velocity_setpoint': float(match.group(9)),
                'velocity_actual': float(match.group(7)),
                'velocity_raw': float(match.group(8)),
                'current': float(match.group(11)),
                'roll_pid_output': float(match.group(11)),
                'yaw_pid_output': float(match.group(12)),
                'left_motor_current': float(match.group(13)),
                'right_motor_current': float(match.group(14)),
                'gyro_rate': float(match.group(19)) if match.group(19) is not None else 0.0,
                'balance_status': 'OK',
                'logging': match.group(18),
                'control_mode': match.group(16)
            }
            mode_str = match.group(16)
            tuning_updates['angle_setpoint'] = float(match.group(15))
            tuning_updates['velocity_setpoint'] = float(match.group(9))
            tuning_updates['velocity_pid_output'] = float(match.group(10))
            tuning_updates['yaw_control_enabled'] = (match.group(17) == "ON")
            if match.group(20) is not None:
                tuning_updates['motor_output_enabled'] = (match.group(20) == '1')
        else:
            # Old cascaded format (no RawVel)
            match = re.search(r'R:([-\d.]+),P:([-\d.]+),Y:([-\d.]+),Err:([-\d.]+),YawErr:([-\d.]+),Vel:([-\d.]+),VelSet:([-\d.]+),VelPID:([-\d.]+),RollOut:([-\d.]+),YawOut:([-\d.]+),Left:([-\d.]+),Right:([-\d.]+),Setpt:([-\d.]+),Mode:(\w+),Yaw:(\w+),Log:(\w+)', line)
            if match:
                imu_update = {
                    'roll': float(match.group(1)),
                    'pitch': float(match.group(2)),
                    'yaw': float(match.group(3)),
                    'position': 0.0,
                    'velocity_setpoint': float(match.group(7)),
                    'velocity_actual': float(match.group(6)),
                    'current': float(match.group(9)),
                    'roll_pid_output': float(match.group(9)),
                    'yaw_pid_output': float(match.group(10)),
                    'left_motor_current': float(match.group(11)),
                    'right_motor_current': float(match.group(12)),
                    'balance_status': 'OK',
                    'logging': match.group(16),
                    'control_mode': match.group(14)
                }
                mode_str = match.group(14)
                tuning_updates['angle_setpoint'] = float(match.group(13))
                tuning_updates['velocity_setpoint'] = float(match.group(7))
                tuning_updates['velocity_pid_output'] = float(match.group(8))
                tuning_updates['yaw_control_enabled'] = (match.group(15) == "ON")
            else:
                # Try old cascaded format (Pos, VelSet, VelAct)
                match = re.search(r'R:([-\d.]+),P:([-\d.]+),Y:([-\d.]+),Pos:([-\d.]+),VelSet:([-\d.]+),VelAct:([-\d.]+),Curr:([-\d.]+),Bal:(\w+),Log:(\w+)', line)
                if match:
                    imu_update = {
                        'roll': float(match.group(1)),
                        'pitch': float(match.group(2)),
                        'yaw': float(match.group(3)),
                        'position': float(match.group(4)),
                        'velocity_setpoint': float(match.group(5)),
                        'velocity_actual': float(match.group(6)),
                        'current': float(match.group(7)),
                        'balance_status': match.group(8),
                        'logging': match.group(9)
                    }
                    tuning_updates['velocity_setpoint'] = float(match.group(5))
                else:
                    # Try new single-loop format with motor currents
                    match = re.search(r'R:([-\d.]+),P:([-\d.]+),Y:([-\d.]+),Err:([-\d.]+),YawErr:([-\d.]+),RollOut:([-\d.]+),YawOut:([^,]+),Left:([-\d.]+),Right:([-\d.]+),Setpt:([-\d.]+),Drive:([-\d.]+),Mode:(\w+),Yaw:(\w+),Log:(\w+)', line)
                    if match:
                        yaw_out_str = match.group(7)
                        try:
                            yaw_out = float(yaw_out_str) if 'nan' not in yaw_out_str.lower() else 0.0
                        except (ValueError, TypeError):
                            yaw_out = 0.0
                        imu_update = {
                            'roll': float(match.group(1)),
                            'pitch': float(match.group(2)),
                            'yaw': float(match.group(3)),
                            'position': 0.0,
                            'velocity_setpoint': 0.0,
                            'velocity_actual': 0.0,
                            'current': float(match.group(6)),
                            'roll_pid_output': float(match.group(6)),
                            'yaw_pid_output': yaw_out,
                            'left_motor_current': float(match.group(8)),
                            'right_motor_current': float(match.group(9)),
                            'balance_status': 'OK',
                            'logging': match.group(14),
                            'control_mode': match.group(12)
                        }
                        mode_str = match.group(12)
                        setpoint_from_stream = float(match.group(10))
                        tuning_updates['angle_setpoint'] = setpoint_from_stream
                        tuning_updates['drive_offset'] = float(match.group(11))
                        tuning_updates['yaw_control_enabled'] = (match.group(13) == "ON")
                    else:
                        # Fallback: format without yaw info
                        match = re.search(r'R:([-\d.]+),P:([-\d.]+),Y:([-\d.]+),Err:([-\d.]+),Curr:([-\d.]+),Setpt:([-\d.]+)(?:,Drive:([-\d.]+))?,Mode:(\w+),Log:(\w+)', line)
                        if match:
                            imu_update = {
                                'roll': float(match.group(1)),
                                'pitch': float(match.group(2)),
                                'yaw': float(match.group(3)),
                                'position': 0.0,
                                'velocity_setpoint': 0.0,
                                'velocity_actual': 0.0,
                                'current': float(match.group(5)),
                                'balance_status': 'OK',
                                'logging': match.group(9),
                                'control_mode': match.group(8)
                            }
                            mode_str = match.group(8)
                            setpoint_from_stream = float(match.group(6))
                            tuning_updates['angle_setpoint'] = setpoint_from_stream
                            if match.group(7) is not None:
                                tuning_updates['drive_offset'] = float(match.group(7))

        # Field-based fallback: recover if full-line regex failed but key fields exist
        if imu_update is None and 'R:' in line and 'RollOut:' in line:
            def _f(key):
                m = re.search(rf'{key}:([-\d.]+)', line)
                return float(m.group(1)) if m else None
            def _s(key):
                m = re.search(rf'{key}:(\w+)', line)
                return m.group(1) if m else None
            roll = _f('R')
            roll_out = _f('RollOut')
            if roll is not None and roll_out is not None:
                imu_update = {
                    'roll': roll,
                    'pitch': _f('P') or 0.0,
                    'yaw': _f('Y') or 0.0,
                    'angle_input': _f('AI') if _f('AI') is not None else roll,
                    'position': 0.0,
                    'velocity_setpoint': _f('VelSet') or 0.0,
                    'velocity_actual': _f('Vel') or 0.0,
                    'velocity_raw': _f('RawVel') or 0.0,
                    'current': roll_out,
                    'roll_pid_output': roll_out,
                    'yaw_pid_output': _f('YawOut') or 0.0,
                    'left_motor_current': _f('Left') or 0.0,
                    'right_motor_current': _f('Right') or 0.0,
                    'gyro_rate': _f('GyroRate') or 0.0,
                    'balance_status': 'OK',
                    'logging': _s('Log') or 'OFF',
                    'control_mode': _s('Mode') or 'PID',
                }
                mode_str = imu_update['control_mode']
                if _f('Setpt') is not None:
                    tuning_updates['angle_setpoint'] = _f('Setpt')
                if _f('VelSet') is not None:
                    tuning_updates['velocity_setpoint'] = _f('VelSet')
                if _f('VelPID') is not None:
                    tuning_updates['velocity_pid_output'] = _f('VelPID')
                yaw_ctrl = _s('Yaw')
                if yaw_ctrl in ('ON', 'OFF'):
                    tuning_updates['yaw_control_enabled'] = (yaw_ctrl == 'ON')
        
        # Now update data structures with minimal lock time
        if imu_update:
            t = time.time() - self.start_time
            with self.lock:
                self.last_data_time = time.time()
                self.imu_data.update(imu_update)
                # Add to plot data
                self.plot_data['time'].append(t)
                self.plot_data['roll'].append(imu_update['roll'])
                self.plot_data['pitch'].append(imu_update['pitch'])
                self.plot_data['current'].append(imu_update['current'])
            
        # Parse data streaming status messages (no lock needed)
        if 'Data streaming RESUMED' in line or 'Data streaming FORCED ON' in line:
            print("INFO: Data streaming is now ON")
        elif 'Data streaming PAUSED' in line or '⏸️  Data streaming PAUSED' in line:
            print("WARNING: Data streaming is PAUSED. Click 'Toggle Stream' or reconnect (sends '!').")
        
        # Parse all tuning values and stats OUTSIDE the lock
        # (tuning_updates and comm_updates already initialized at start of function)
        
        # Parse I2C stats: 📊 I2C Stats: Success=1234 (99.5%), Fail=6, Total=1240
        match = re.search(r'I2C Stats: Success=(\d+)\s+\(([\d.]+)%\),\s+Fail=(\d+)', line)
        if match:
            comm_updates['imu_success'] = int(match.group(1))
            comm_updates['imu_fail'] = int(match.group(3))
            rate = float(match.group(2))
            comm_updates['imu_rate'] = rate
            comm_updates['imu_hz'] = 400.0 * (rate / 100.0)
        
        # Parse VESC stats: 📊 VESC Stats: Success=567 (98.2%), Fail=10
        match = re.search(r'VESC Stats: Success=(\d+)\s+\(([\d.]+)%\),\s+Fail=(\d+)', line)
        if match:
            comm_updates['vesc_success'] = int(match.group(1))
            comm_updates['vesc_fail'] = int(match.group(3))
            rate = float(match.group(2))
            comm_updates['vesc_rate'] = rate
            comm_updates['vesc_hz'] = 67.0 * (rate / 100.0)
        
        # Parse tuning values (do all regex outside lock)
        # ORDER IS CRITICAL: Most specific patterns FIRST to prevent false matches
        for pattern, key in [
            # Velocity PID parsing - MUST come FIRST (most specific)
            # Use word boundaries and ensure "Velocity" is matched as whole word to prevent "Vel" substring matches
            (r'\bVelocity\s+Kp\s*=\s*([\d.]+)', 'Kp_vel'),  # Matches "Velocity Kp = X.XX" (tuning command response)
            (r'\bVelocity\s+Ki\s*=\s*([\d.]+)', 'Ki_vel'),  # Matches "Velocity Ki = X.XX" (tuning command response)
            (r'\bVelocity\s+Kd\s*=\s*([\d.]+)', 'Kd_vel'),  # Matches "Velocity Kd = X.XX" (tuning command response)
            (r'\bVelocity\s+Kp:\s+([\d.]+)', 'Kp_vel'),  # Matches "Velocity Kp: X.XX" (printTuningValues)
            (r'\bVelocity\s+Ki:\s+([\d.]+)', 'Ki_vel'),  # Matches "Velocity Ki: X.XX" (printTuningValues)
            (r'\bVelocity\s+Kd:\s+([\d.]+)', 'Kd_vel'),  # Matches "Velocity Kd: X.XX" (printTuningValues)
            # Short form "Vel Kp" - must have word boundary before "Vel" to prevent matching "Velocity"
            (r'\bVel\s+Kp\s*=\s*([\d.]+)', 'Kp_vel'),  # Short form "Vel Kp = X.XX" (must be separate word, not substring)
            (r'\bVel\s+Ki\s*=\s*([\d.]+)', 'Ki_vel'),  # Short form "Vel Ki = X.XX"
            (r'\bVel\s+Kd\s*=\s*([\d.]+)', 'Kd_vel'),  # Short form "Vel Kd = X.XX"
            # Velocity debug line format: 🔍 VEL: ... [Kp=X.XXX Ki=X] - MUST come before generic patterns
            (r'🔍\s+VEL:.*\[Kp=([\d.]+)\s+Ki=([\d.]+)\]', None),  # Special case - parse both Kp_vel and Ki_vel from debug line
            # Angle PID parsing - MUST come BEFORE generic patterns
            (r'\bRoll Kp\s*=\s*([\d.]+)', 'Kp'),  # Matches "Roll Kp = X.XX" (tuning command response)
            (r'\bRoll Ki\s*=\s*([\d.]+)', 'Ki'),  # Matches "Roll Ki = X.XX" (tuning command response)
            (r'\bRoll Kd\s*=\s*([\d.]+)', 'Kd'),  # Matches "Roll Kd = X.XX" (tuning command response)
            (r'\bRoll Kp:\s+([\d.]+)', 'Kp'),  # Matches "Roll Kp: X.XX" (printTuningValues)
            (r'\bRoll Ki:\s+([\d.]+)', 'Ki'),  # Matches "Roll Ki: X.XX" (printTuningValues)
            (r'\bRoll Kd:\s+([\d.]+)', 'Kd'),  # Matches "Roll Kd: X.XX" (printTuningValues)
            (r'\bAngle Kp\s*=\s*([\d.]+)', 'Kp'),  # Matches "Angle Kp = X.XX" (tuning command response)
            (r'\bAngle Ki\s*=\s*([\d.]+)', 'Ki'),  # Matches "Angle Ki = X.XX" (tuning command response)
            (r'\bAngle Kd\s*=\s*([\d.]+)', 'Kd'),  # Matches "Angle Kd = X.XX" (tuning command response)
            (r'\bAngle Kp:\s+([\d.]+)', 'Kp'),  # Matches "Angle Kp: X.XX" (printTuningValues format)
            (r'\bAngle Ki:\s+([\d.]+)', 'Ki'),  # Matches "Angle Ki: X.XX" (printTuningValues format)
            (r'\bAngle Kd:\s+([\d.]+)', 'Kd'),  # Matches "Angle Kd: X.XX" (printTuningValues format)
            (r'Roll Gains:\s+Kp=([\d.]+),\s+Ki=([\d.]+),\s+Kd=([\d.]+)', None),  # Special case for combined
            # Yaw PID parsing - MUST come BEFORE generic Kp/Ki/Kd patterns to avoid false matches
            (r'\bYaw Kp\s*=\s*([\d.]+)', 'Kp_yaw'),  # Matches "Yaw Kp = 0.50" (tuning command response)
            (r'\bYaw Ki\s*=\s*([\d.]+)', 'Ki_yaw'),  # Matches "Yaw Ki = 0.00" (tuning command response)
            (r'\bYaw Kd\s*=\s*([\d.]+)', 'Kd_yaw'),  # Matches "Yaw Kd = 0.10" (tuning command response)
            (r'\bKp_yaw:\s+([\d.]+)', 'Kp_yaw'),  # Matches "Kp_yaw: X.XX" (printTuningValues)
            (r'\bKi_yaw:\s+([\d.]+)', 'Ki_yaw'),  # Matches "Ki_yaw: X.XX" (printTuningValues)
            (r'\bKd_yaw:\s+([\d.]+)', 'Kd_yaw'),  # Matches "Kd_yaw: X.XX" (printTuningValues)
            (r'\bKp_yaw\s*=\s*([\d.]+)', 'Kp_yaw'),  # Fallback pattern
            (r'\bKi_yaw\s*=\s*([\d.]+)', 'Ki_yaw'),  # Fallback pattern
            (r'\bKd_yaw\s*=\s*([\d.]+)', 'Kd_yaw'),  # Fallback pattern
            # Explicit key-value patterns (most specific)
            (r'Kp_angle:\s+([\d.]+)', 'Kp_angle'),
            (r'Ki_angle:\s+([\d.]+)', 'Ki_angle'),
            (r'Kd_angle:\s+([\d.]+)', 'Kd_angle'),
            (r'Kp_vel:\s+([\d.]+)', 'Kp_vel'),
            (r'Ki_vel:\s+([\d.]+)', 'Ki_vel'),
            (r'Kd_vel:\s+([\d.]+)', 'Kd_vel'),
            # Other specific patterns
            (r'Max Current:\s+([\d.]+)A', 'max_current'),
            (r'Max Current\s*=\s*([\d.]+)A', 'max_current'),
            (r'Angle Filter Alpha\s*=\s*([\d.]+)', 'angle_filter_alpha'),
            (r'Angle Filter Alpha:\s+([\d.]+)', 'angle_filter_alpha'),
            (r'Angle Setpoint:\s+([-\d.]+)', 'angle_setpoint'),
            (r'Base Angle Setpoint:\s+([-\d.]+)°', 'angle_setpoint'),
            (r'Angle Setpoint\s*=\s*([-\d.]+)°', 'angle_setpoint'),
            (r'Deadband:\s+([\d.]+)', 'deadband'),
            (r'Deadband\s*=\s*([\d.]+)°', 'deadband'),
            (r'Drive Offset:\s+([-\d.]+)°', 'drive_offset'),
            (r'Drive Offset\s*=\s*([-\d.]+)°', 'drive_offset'),
            (r'Yaw Setpoint:\s+([-\d.]+)°', 'yaw_setpoint'),
            (r'Yaw Control:\s+(\w+)', 'yaw_control_enabled'),  # Will parse "ENABLED" or "DISABLED"
            (r'useVelocityLoop:\s+(\w+)', 'use_vel_loop'),     # "ON" or "OFF"
            (r'Velocity loop\s+(\w+)', 'use_vel_loop'),        # "ENABLED" or "DISABLED" (after pressing v)
            (r'Motor Output:\s+(ENABLED|DISABLED|ON|OFF)\b', 'motor_output_enabled'), # authoritative only
            (r'Motor output\s+(ENABLED|DISABLED|ON|OFF)\b', 'motor_output_enabled'),  # legacy (after pressing o)
            (r'Fine Adjust:\s+(\w+)', 'fine_adjust'),  # "ON" or "OFF" (after pressing t)
            # Legacy patterns for backward compatibility (deprecated - should not match if Roll/Yaw/Velocity labels are present)
            # Use negative lookbehind to prevent matching if Roll/Yaw/Velocity prefix exists
            # NOTE: Lookbehind must be fixed-width, so we use single space \s (not \s+)
            (r'(?<!Roll )(?<!Yaw )(?<!Velocity )(?<!Vel )Kp:\s+([\d.]+)\s+Ki:\s+([\d.]+)\s+Kd:\s+([\d.]+)', None),  # Special case - only if no prefix
            (r'^\s+(?<!Roll )(?<!Yaw )(?<!Velocity )(?<!Vel )Kp:\s+([\d.]+)', 'Kp'),  # Only at start of line, no prefix
            (r'^\s+(?<!Roll )(?<!Yaw )(?<!Velocity )(?<!Vel )Ki:\s+([\d.]+)', 'Ki'),  # Only at start of line, no prefix
            (r'^\s+(?<!Roll )(?<!Yaw )(?<!Velocity )(?<!Vel )Kd:\s+([\d.]+)', 'Kd'),  # Only at start of line, no prefix
            # Generic patterns with negative lookbehind to prevent matching Roll/Yaw/Velocity variants (LAST RESORT)
            # IMPORTANT: Must check for "Velocity" and "Vel" as separate words to prevent false matches
            # CRITICAL: Exclude velocity debug line format [Kp=... Ki=...] - use negative lookahead
            # Use fixed-width lookbehind (single space) - Python regex requires fixed-width
            (r'(?<!Roll )(?<!Yaw )(?<!Velocity )(?<!Vel )(?!.*\[Kp=)\bKp\s*=\s*([\d.]+)', 'Kp'),  # Exclude [Kp=...] in brackets (velocity debug)
            (r'(?<!Roll )(?<!Yaw )(?<!Velocity )(?<!Vel )(?!.*\[Ki=)\bKi\s*=\s*([\d.]+)', 'Ki'),  # Exclude [Ki=...] in brackets (velocity debug)
            (r'(?<!Roll )(?<!Yaw )(?<!Velocity )(?<!Vel )\bKd\s*=\s*([\d.]+)', 'Kd'),  # Negative lookbehind prevents prefixes from matching
        ]:
            match = re.search(pattern, line)
            if match:
                if key is None:  # Special case for combined Kp/Ki/Kd or velocity debug line
                    # Check if this is the velocity debug line format
                    if '🔍' in pattern or 'VEL:' in pattern:
                        # Velocity debug line: [Kp=X.XXX Ki=X] -> extract Kp_vel and Ki_vel
                        tuning_updates['Kp_vel'] = float(match.group(1))
                        tuning_updates['Ki_vel'] = float(match.group(2))
                    else:
                        # Roll Gains format: Kp=X, Ki=Y, Kd=Z -> extract Angle Kp, Ki, Kd
                        tuning_updates['Kp'] = float(match.group(1))
                        tuning_updates['Ki'] = float(match.group(2))
                        tuning_updates['Kd'] = float(match.group(3))
                    break  # Stop after first match for special cases
                elif key == 'yaw_control_enabled':
                    # Parse "ENABLED" or "DISABLED" to boolean
                    tuning_updates[key] = (match.group(1).upper() == "ENABLED")
                    break  # Stop after first match
                elif key == 'use_vel_loop':
                    # Parse "ON"/"OFF" or "ENABLED"/"DISABLED" to boolean
                    raw = match.group(1).upper()
                    tuning_updates[key] = (raw == "ON" or raw == "ENABLED")
                    break
                elif key == 'motor_output_enabled':
                    # Parse "ENABLED"/"DISABLED" to boolean
                    raw = match.group(1).upper()
                    tuning_updates[key] = (raw == "ENABLED" or raw == "ON")
                    break
                elif key == 'fine_adjust':
                    # Parse "ON"/"OFF" (firmware prints "Fine Adjust: ON" or "OFF")
                    raw = match.group(1).upper()
                    tuning_updates[key] = (raw == "ON")
                    break
                else:
                    tuning_updates[key] = float(match.group(1))
                    break  # CRITICAL: Stop after first match to prevent multiple patterns from overwriting
        
        # Parse control direction settings (no lock needed for boolean flags)
        match = re.search(r'Motor Directions:\s+(\w+)', line)
        if match:
            with self.lock:
                self.motor_directions_swapped = (match.group(1) == "SWAPPED")
        
        match = re.search(r'Roll Sign:\s+(\w+)', line)
        if match:
            with self.lock:
                self.roll_sign_inverted = (match.group(1) == "INVERTED")

        # Stage 2 containment: skip string scans on high-frequency R: lines
        new_safety_event = None
        new_imu_diag = None
        if not line.startswith('R:'):
            if line.startswith('IMU_DIAG:'):
                stripped = line.strip()
                tuning_updates['motor_output_enabled'] = False
                new_imu_diag = stripped
                new_safety_event = stripped
            elif any(tag in line for tag in (
                'TIP-OVER LATCH',
                'REMOTE KILL (#KILL)',
                'OVERSPEED',
                'LOOP STALL',
                'VESC LINK LOST',
                'IMU COMMUNICATION LOST',
                'IMU GYROSCOPE STALE',
            )):
                tuning_updates['motor_output_enabled'] = False
                new_safety_event = line.strip()
            elif ('Motor Output: ARM REJECTED' in line or
                  '#CLEAR REJECTED' in line or
                  '#IMU_RESET REJECTED' in line or
                  'REJECTED while armed' in line):
                # Do NOT overwrite motor_output_enabled on ARM REJECTED; wait for authoritative Arm:0/1.
                new_safety_event = line.strip()
            elif 'ARMED WITH VELOCITY LOOP OFF' in line or 'BATTERY LOW' in line:
                # Warnings only: the motors are still on.
                new_safety_event = line.strip()
            elif ('Fault latches cleared' in line or
                  'IMU_RESET:' in line or
                  'Motor Output: ENABLED' in line or
                  'Motor Output: DISABLED' in line):
                new_safety_event = line.strip()
        
        # Now update data structures with minimal lock time
        if tuning_updates or comm_updates or new_safety_event is not None or new_imu_diag is not None:
            with self.lock:
                if tuning_updates:
                    self.tuning_values.update(tuning_updates)
                if comm_updates:
                    self.comm_stats.update(comm_updates)
                if new_safety_event is not None:
                    self.last_safety_event = new_safety_event
                if new_imu_diag is not None:
                    self.last_imu_diag = new_imu_diag
    
    def _parse_key_value_line(self, line, prefix, key_map, bool_keys=()):
        """Parse PREFIX:key=value,... into tuning_values using key_map."""
        if not line.startswith(prefix):
            return {}
        data_str = line[len(prefix):].strip()
        updates = {}
        for pair in data_str.split(','):
            if '=' not in pair:
                continue
            key, value = pair.split('=', 1)
            key = key.strip()
            value = value.strip()
            gui_key = key_map.get(key)
            if not gui_key:
                continue
            try:
                if gui_key in bool_keys:
                    updates[gui_key] = (value == '1')
                else:
                    updates[gui_key] = float(value)
            except ValueError:
                self._debug_log(f"Could not parse {prefix} value: {key}={value}", "WARNING")
        return updates

    def _parse_gains_data(self, line):
        """Parse GAINS: line into displayed angle/motor/velocity-loop state.

        Example:
          GAINS:Kp=1.50,Ki=0.00,Kd=0.060,Setpt=-0.84,MaxI=2.0,Filt=0.25,VelLoop=0,Notch=0,Dither=0.08@40Hz
        """
        key_map = {
            'Kp': 'Kp',
            'Ki': 'Ki',
            'Kd': 'Kd',
            'Setpt': 'angle_setpoint',
            'MaxI': 'max_current',
            'Filt': 'angle_filter_alpha',
            'VelLoop': 'use_vel_loop',
            'Dither': 'dither_amp',
            'Notch': 'wobble_filter',
            'Shake': 'shake_filter',
        }
        gains_updates = self._parse_key_value_line(
            line.split('@', 1)[0], 'GAINS:', key_map, bool_keys=('use_vel_loop', 'wobble_filter', 'shake_filter')
        )
        if gains_updates:
            with self.lock:
                self.tuning_values.update(gains_updates)

    def _parse_i2c_data(self, line):
        """Parse I2C:khz=400,rv=200,...,timeouts=0 into tuning_values['imu_bus']."""
        keys = ('khz', 'rv', 'gyro', 'readUs', 'maxReadUs', 'busy', 'step',
                'empty', 'bad', 'resets', 'timeouts')
        stats = self._parse_key_value_line(line, 'I2C:', {k: k for k in keys})
        if stats:
            with self.lock:
                self.tuning_values['imu_bus'] = stats

    def _parse_wheels_data(self, line):
        """Parse WHEELS:hzL=50,hzR=50,match=1,trim=0.120,... into tuning_values['wheels']."""
        keys = ('hzL', 'hzR', 'match', 'trim', 'diff', 'velKp', 'velKi', 'yawKp', 'hold', 'pos', 'posErr', 'posTrim')
        stats = self._parse_key_value_line(line, 'WHEELS:', {k: k for k in keys})
        if stats:
            with self.lock:
                self.tuning_values['wheels'] = stats

    def _parse_sync_data(self, line):
        """Parse SYNC line from firmware and update all tuning values
        Format: SYNC:Kp=1.50,Ki=0.00,Kd=0.03,Kp_vel=1.00,Ki_vel=0.00,Kd_vel=0.00,
                Kp_yaw=0.00,Ki_yaw=0.00,Kd_yaw=0.00,setpoint=-0.70,maxCurrent=6.50,
                angleFilterAlpha=0.25,
                velSetpoint=0.00,yawEnabled=1,fineAdjust=0,useVelLoop=0
        """
        self._debug_log(f"Parsing SYNC data: {line[:80]}...")
        key_map = {
            'Kp': 'Kp',
            'Ki': 'Ki',
            'Kd': 'Kd',
            'Kp_vel': 'Kp_vel',
            'Ki_vel': 'Ki_vel',
            'Kd_vel': 'Kd_vel',
            'Kp_yaw': 'Kp_yaw',
            'Ki_yaw': 'Ki_yaw',
            'Kd_yaw': 'Kd_yaw',
            'setpoint': 'angle_setpoint',
            'maxCurrent': 'max_current',
            'angleFilterAlpha': 'angle_filter_alpha',
            'velSetpoint': 'velocity_setpoint',
            'yawEnabled': 'yaw_control_enabled',
            'fineAdjust': 'fine_adjust',
            'useVelLoop': 'use_vel_loop',
            'leftMotorSign': 'left_motor_sign',
            'rightMotorSign': 'right_motor_sign',
            'leftVelSign': 'left_vel_sign',
            'rightVelSign': 'right_vel_sign'
        }
        sync_updates = self._parse_key_value_line(
            line, 'SYNC:', key_map,
            bool_keys=('yaw_control_enabled', 'fine_adjust', 'use_vel_loop')
        )
        if sync_updates:
            with self.lock:
                self.tuning_values.update(sync_updates)
            self._debug_log(f"SYNC complete: Updated {len(sync_updates)} parameters")
            print(f"✓ Synced {len(sync_updates)} parameters from firmware")
    
    def request_sync(self):
        """Request firmware to send current parameter values"""
        if self.connected and self.ser:
            try:
                self._debug_log("Requesting parameter sync from firmware")
                self.ser.write(b'@')
                self.ser.flush()
                print("📡 Requesting parameter sync from firmware...")
            except Exception as e:
                self._debug_log(f"Failed to send sync request: {e}", "ERROR")
    
    def get_data(self):
        """Get current data (thread-safe)"""
        with self.lock:
            return {
                'imu': self.imu_data.copy(),
                'comm': self.comm_stats.copy(),
                'tuning': self.tuning_values.copy(),
                'plot': {k: list(v) for k, v in self.plot_data.items()},
                'connected': self.connected,
                'last_update': self.last_data_time,
                'roll_sign_inverted': self.roll_sign_inverted,
                'motor_directions_swapped': self.motor_directions_swapped,
                'last_safety_event': self.last_safety_event,
                'last_imu_diag': self.last_imu_diag
            }


class RobotTuningGUI:
    """Main GUI application"""
    def __init__(self, root, scale=1.0):
        self.root = root
        self.root.title("Robot Tuning GUI - Self-Balancing Robot")
        self._ui_scale = scale
        
        # Determine font scale based on screen resolution and DPI
        self._setup_scaling()
        
        # Configure ttk.Style for ttk widgets (ttk buttons don't support font directly)
        self.style = ttk.Style()
        self.style.configure("Large.TButton", font=self.medium_font, padding=(8, 4))
        self.style.configure("Medium.TButton", font=self.medium_font, padding=(6, 3))
        self.style.configure("TLabel", font=self.default_font)
        self.style.configure("TLabelframe.Label", font=self.medium_font)
        self.style.configure("TCheckbutton", font=self.default_font)
        self.style.configure("TCombobox", font=self.default_font)
        
    def _setup_scaling(self):
        """Configure fonts and geometry to look good on both standard and HiDPI displays."""
        screen_w = self.root.winfo_screenwidth()
        screen_h = self.root.winfo_screenheight()
        
        # Use tkinter's current scaling (already adjusted by detect_scale_factor in main)
        tk_scale = self.root.tk.call('tk', 'scaling')
        # tk scaling of ~1.33 is "normal" (96 DPI); higher means HiDPI was detected
        # We use font points which should scale with tk scaling, but we also
        # bump base sizes to be comfortable on large monitors
        
        # Determine base font size from resolution, then apply user scale
        base_size = 11
        if screen_w >= 2560 or screen_h >= 1600:
            base_size = 12
        if screen_w >= 3200 or screen_h >= 2000:
            base_size = 13
        
        # Apply user-supplied scale factor (--scale flag or 1.0 default)
        ui_scale = getattr(self, '_ui_scale', 1.0)
        base_size = max(7, round(base_size * ui_scale))
        
        self.default_font = ("DejaVu Sans", base_size)
        self.large_font = ("DejaVu Sans", base_size + 6, "bold")
        self.medium_font = ("DejaVu Sans", base_size + 2)
        self.small_font = ("DejaVu Sans", base_size - 1)
        self.button_font = ("DejaVu Sans", base_size + 1)
        
        # Window geometry: responsive across laptop and ultrawide displays
        win_w = min(int(screen_w * 0.80), 1800, max(840, screen_w - 40))
        win_h = min(int(screen_h * 0.82), 1050, max(560, screen_h - 60))
        win_w = max(win_w, min(840, screen_w))
        win_h = max(win_h, min(560, screen_h))
        self.root.minsize(min(840, screen_w), min(560, screen_h))
        # Center on screen
        x = max(0, (screen_w - win_w) // 2)
        y = max(0, (screen_h - win_h) // 2 - 20)
        self.root.geometry(f"{win_w}x{win_h}+{x}+{y}")
        
        # Store scale info for widgets that need manual sizing
        self.base_font_size = base_size
        self._plot_resize_job = None
        self._last_arm_status_shown = object()
        
        print(f"Display: {screen_w}x{screen_h}, tk_scaling={tk_scale:.2f}, ui_scale={ui_scale:.2f}x, font_base={base_size}pt, window={win_w}x{win_h}")

        # Combobox font= only styles the closed entry; popdown Listbox needs option_add
        combo_font = f"{{{self.default_font[0]}}} {self.default_font[1]}"
        self.root.option_add("*TCombobox*Listbox.font", combo_font)
    
        # Set up log directory (in same directory as script)
        script_dir = os.path.dirname(os.path.abspath(__file__))
        log_dir = os.path.join(script_dir, "logs")
        self.serial_reader = SerialReader(log_dir=log_dir)
        self.serial_reader.gui = self  # Allow SerialReader to update GUI elements
        self.log_dir = log_dir
        self.update_job = None
        self.last_plot_update_time = 0.0
        
        self.setup_ui()
        self.refresh_devices()
        self.start_updates()
    
    def _set_split_ratio(self, plot_fraction):
        """Set draggable PanedWindow sash to give plot_fraction of total width."""
        try:
            self.main_paned.update_idletasks()
            total_w = self.main_paned.winfo_width()
            if total_w > 200:
                self.main_paned.sashpos(0, int(total_w * plot_fraction))
        except Exception:
            pass

    def setup_ui(self):
        """Setup the user interface with resizable split pane and responsive scaling"""
        pad = 5  # Standard padding
        
        # Top toolbar: Connection controls + layout presets
        toolbar = ttk.Frame(self.root, padding=str(pad))
        toolbar.pack(fill=tk.X)
        
        # Device selection (flexible width so toolbar fits narrow windows)
        ttk.Label(toolbar, text="Device:", font=self.medium_font).pack(side=tk.LEFT, padx=(pad, 2))
        self.device_var = tk.StringVar()
        self.device_combo = ttk.Combobox(
            toolbar, textvariable=self.device_var, width=34, state="readonly", font=self.default_font
        )
        self.device_combo.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=pad)
        self.device_combo.bind('<<ComboboxSelected>>', self._on_device_selected)
        
        tk.Button(toolbar, text="Refresh", command=self.refresh_devices,
                  font=self.button_font, padx=6, pady=3).pack(side=tk.LEFT, padx=2)
        self.connect_btn = tk.Button(toolbar, text="Connect", command=self.toggle_connection,
                                     font=self.button_font, padx=8, pady=3)
        self.connect_btn.pack(side=tk.LEFT, padx=2)
        
        # Status indicators
        self.status_label = ttk.Label(toolbar, text="Disconnected", foreground="red", font=self.medium_font)
        self.status_label.pack(side=tk.LEFT, padx=pad * 2)
        
        self.log_status_label = ttk.Label(toolbar, text="Log: OFF", foreground="gray", font=self.medium_font)
        self.log_status_label.pack(side=tk.LEFT, padx=2)
        
        tk.Button(toolbar, text="Toggle Log", command=self.toggle_logging,
                  font=self.button_font, padx=6, pady=3).pack(side=tk.LEFT, padx=2)

        # Quick split-pane presets (draggable sash also available between panes)
        preset_frame = ttk.Frame(toolbar)
        preset_frame.pack(side=tk.RIGHT, padx=(pad, 0))
        ttk.Label(preset_frame, text="Layout:", font=self.small_font, foreground="gray").pack(side=tk.LEFT, padx=(0, 2))
        tk.Button(preset_frame, text="Wide Plot", font=self.small_font, padx=4, pady=2,
                  command=lambda: self._set_split_ratio(0.68)).pack(side=tk.LEFT, padx=1)
        tk.Button(preset_frame, text="50/50", font=self.small_font, padx=4, pady=2,
                  command=lambda: self._set_split_ratio(0.50)).pack(side=tk.LEFT, padx=1)
        tk.Button(preset_frame, text="Wide Controls", font=self.small_font, padx=4, pady=2,
                  command=lambda: self._set_split_ratio(0.38)).pack(side=tk.LEFT, padx=1)
        
        # Status message bar (separate compact row so toolbar never clips)
        self.status_msg_label = ttk.Label(self.root, text="", foreground="gray", font=self.small_font, anchor=tk.W)
        self.status_msg_label.pack(fill=tk.X, padx=pad * 2, pady=(0, 2))
        self.status_msg_timeout = None
        
        # Main content area: draggable horizontal PanedWindow (drag divider to resize)
        self.main_paned = ttk.PanedWindow(self.root, orient=tk.HORIZONTAL)
        self.main_paned.pack(fill=tk.BOTH, expand=True, padx=pad, pady=pad)
        
        # Left pane: IMU Data and Plot
        left_frame = ttk.LabelFrame(self.main_paned, text="IMU Data & Monitoring", padding="8")
        self.main_paned.add(left_frame, weight=3)
        
        # Top section: IMU values in a grid for compact display
        imu_grid = ttk.Frame(left_frame)
        imu_grid.pack(fill=tk.X, pady=pad)
        
        # Roll
        ttk.Label(imu_grid, text="Roll:", font=self.medium_font, width=8).grid(row=0, column=0, sticky=tk.W, padx=2)
        self.roll_label = ttk.Label(imu_grid, text="--", font=self.large_font, width=12, anchor=tk.W)
        self.roll_label.grid(row=0, column=1, sticky=tk.W, padx=5)
        
        # Pitch
        ttk.Label(imu_grid, text="Pitch:", font=self.medium_font, width=8).grid(row=0, column=2, sticky=tk.W, padx=2)
        self.pitch_label = ttk.Label(imu_grid, text="--", font=self.large_font, width=12, anchor=tk.W)
        self.pitch_label.grid(row=0, column=3, sticky=tk.W, padx=5)
        
        # Yaw
        ttk.Label(imu_grid, text="Yaw:", font=self.medium_font, width=8).grid(row=1, column=0, sticky=tk.W, padx=2)
        self.yaw_label = ttk.Label(imu_grid, text="--", font=self.large_font, width=12, anchor=tk.W)
        self.yaw_label.grid(row=1, column=1, sticky=tk.W, padx=5)
        
        # Setpoint info (target angle and error)
        ttk.Label(imu_grid, text="Target:", font=self.medium_font, width=8).grid(row=1, column=2, sticky=tk.W, padx=2)
        self.setpoint_info_label = ttk.Label(imu_grid, text="--", font=self.medium_font, width=12, anchor=tk.W, foreground="blue")
        self.setpoint_info_label.grid(row=1, column=3, sticky=tk.W, padx=5)
        
        # Balance status (prominent)
        ttk.Label(imu_grid, text="Balance:", font=self.medium_font, width=8).grid(row=2, column=0, sticky=tk.W, padx=2)
        self.balance_label = ttk.Label(imu_grid, text="--", font=self.large_font, width=12, anchor=tk.W)
        self.balance_label.grid(row=2, column=1, sticky=tk.W, padx=5)
        
        # Communication stats (compact, side by side)
        comm_frame = ttk.Frame(left_frame)
        comm_frame.pack(fill=tk.X, pady=3)
        
        self.imu_comm_label = ttk.Label(comm_frame, text="IMU: -- Hz (--%)", font=self.medium_font)
        self.imu_comm_label.pack(side=tk.LEFT, padx=10)
        self.vesc_comm_label = ttk.Label(comm_frame, text="VESC: -- Hz (--%)", font=self.medium_font)
        self.vesc_comm_label.pack(side=tk.LEFT, padx=10)
        
        # Plot (takes remaining space)
        self.setup_plot(left_frame)
        
        # Right pane: Tuning Parameters — scrollable & resizable
        right_outer = ttk.LabelFrame(self.main_paned, text="Tuning Parameters (drag divider to resize)", padding="4")
        self.main_paned.add(right_outer, weight=2)

        tuning_canvas = tk.Canvas(right_outer, highlightthickness=0)
        tuning_scrollbar = ttk.Scrollbar(right_outer, orient="vertical", command=tuning_canvas.yview)
        tuning_canvas.configure(yscrollcommand=tuning_scrollbar.set)
        tuning_scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        tuning_canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        tuning_inner = ttk.Frame(tuning_canvas)
        tuning_win_id = tuning_canvas.create_window((0, 0), window=tuning_inner, anchor="nw")

        def _on_tuning_resize(event):
            tuning_canvas.configure(scrollregion=tuning_canvas.bbox("all"))
        tuning_inner.bind("<Configure>", _on_tuning_resize)

        def _on_canvas_resize(event):
            tuning_canvas.itemconfig(tuning_win_id, width=event.width)
            if hasattr(self, 'safety_event_label'):
                self.safety_event_label.configure(wraplength=max(220, event.width - 24))
        tuning_canvas.bind("<Configure>", _on_canvas_resize)

        # Mouse-wheel scrolling across all sidebar children when pointer is over sidebar
        def _scroll_up(event):
            tuning_canvas.yview_scroll(-1, "units")
        def _scroll_down(event):
            tuning_canvas.yview_scroll(1, "units")
        def _scroll_wheel(event):
            tuning_canvas.yview_scroll(-1 * (event.delta // 120), "units")
        def _bind_sidebar_wheel(_event):
            self.root.bind_all("<Button-4>", _scroll_up)
            self.root.bind_all("<Button-5>", _scroll_down)
            self.root.bind_all("<MouseWheel>", _scroll_wheel)
        def _unbind_sidebar_wheel(_event):
            self.root.unbind_all("<Button-4>")
            self.root.unbind_all("<Button-5>")
            self.root.unbind_all("<MouseWheel>")
        right_outer.bind("<Enter>", _bind_sidebar_wheel)
        right_outer.bind("<Leave>", _unbind_sidebar_wheel)

        self.setup_tuning_controls(tuning_inner)
        
        # Bottom toolbar: Action buttons (compact padding so buttons fit narrow windows)
        action_frame = ttk.Frame(self.root, padding=str(pad))
        action_frame.pack(fill=tk.X)
        
        for text, cmd in [
            ("Show All Values", self.show_tuning_values),
            ("Sync Params", self.sync_params),
            ("Load Settings", lambda: self.serial_reader.send_command('g')),
            ("Toggle Stream", lambda: self.serial_reader.send_command(' ')),
            ("Open Logs", self.open_log_folder),
            ("Help", self.show_help),
        ]:
            tk.Button(action_frame, text=text, command=cmd,
                      font=self.button_font, padx=8, pady=4).pack(side=tk.LEFT, padx=3)

        tk.Button(action_frame, text="💾 Save Settings (k)",
                  command=lambda: self.serial_reader.send_command('k'),
                  font=self.button_font, padx=8, pady=4,
                  background="#27ae60", foreground="white",
                  activebackground="#1e8449", activeforeground="white"
                  ).pack(side=tk.LEFT, padx=3)

        # Open with a balanced split so both plot and sidebar fit cleanly
        self.root.after(120, lambda: self._set_split_ratio(0.54))
    
    def setup_plot(self, parent):
        """Setup matplotlib plot with DPI-aware sizing and debounced resize"""
        # Use 100 DPI for sharper rendering on HiDPI; matplotlib respects this
        plot_dpi = 100
        plot_fontsize = max(10, self.base_font_size - 1)
        
        self.fig, self.ax = plt.subplots(figsize=(6.5, 4.0), dpi=plot_dpi)
        self.ax.set_xlabel("Time (s)", fontsize=plot_fontsize)
        self.ax.set_ylabel("Value", fontsize=plot_fontsize)
        self.ax.set_title("Real-time Data", fontsize=plot_fontsize + 2, fontweight='bold')
        self.ax.grid(True, alpha=0.3)
        self.ax.tick_params(labelsize=plot_fontsize - 1)
        
        self.line_roll, = self.ax.plot([], [], label="Roll (°)", color='blue', linewidth=2)
        self.line_pitch, = self.ax.plot([], [], label="Pitch (°)", color='green', linewidth=2)
        self.line_current, = self.ax.plot([], [], label="Current (A)", color='red', linewidth=2)
        self.ax.legend(fontsize=plot_fontsize - 1, loc='upper right')
        
        self.canvas = FigureCanvasTkAgg(self.fig, parent)
        canvas_widget = self.canvas.get_tk_widget()
        canvas_widget.pack(fill=tk.BOTH, expand=True, pady=4)

        def _do_plot_refit():
            self._plot_resize_job = None
            try:
                self.canvas.draw_idle()
                self.fig.tight_layout(pad=1.0)
            except Exception:
                pass

        def _on_plot_configure(_event):
            if self._plot_resize_job is not None:
                self.root.after_cancel(self._plot_resize_job)
            self._plot_resize_job = self.root.after(120, _do_plot_refit)

        # add="+" keeps Matplotlib's built-in FigureCanvasTkAgg.resize() handler intact
        canvas_widget.bind("<Configure>", _on_plot_configure, add="+")
    
    def setup_tuning_controls(self, parent):
        """Setup tuning parameter controls with larger, more readable layout"""
        # Initialize param_labels dictionary first
        self.param_labels = {}
        self.last_param_values = {}  # Track previous values for change detection
        self.fine_adjust_enabled = tk.BooleanVar(value=False)
        self.fine_adjust_state = False

        # Global step-size mode (firmware `t`) — applies to all ↑/↓ params, not Angle PID only
        fine_frame = ttk.LabelFrame(parent, text="Adjustment Mode", padding="6")
        fine_frame.pack(fill=tk.X, pady=3)
        ttk.Label(fine_frame, text="Fine Adjust:", font=self.medium_font, width=14).pack(side=tk.LEFT, padx=2)
        ttk.Checkbutton(
            fine_frame,
            text="Enable smaller steps (t)",
            variable=self.fine_adjust_enabled,
            command=self.toggle_fine_adjust
        ).pack(side=tk.LEFT, padx=2)
        
        # Angle PID Control (Inner Loop)
        pid_frame = ttk.LabelFrame(parent, text="Angle PID Control (Inner Loop)", padding="6")
        pid_frame.pack(fill=tk.X, pady=3)
        
        self.create_param_control(pid_frame, "Kp", 'p', 'P', 'Kp', 0.5)
        self.create_param_control(pid_frame, "Ki", 'i', 'I', 'Ki', 0.05)
        # Note: 'd' toggles diagnostic mode, 'j' decreases Kd, 'D' increases Kd
        self.create_param_control(pid_frame, "Kd", 'j', 'D', 'Kd', 0.05)
        self.create_param_control(pid_frame, "Filter Alpha", 'a', 'A', 'angle_filter_alpha', 0.05)
        
        # Diagnostic Mode Toggle
        diag_frame = ttk.Frame(pid_frame)
        diag_frame.pack(fill=tk.X, pady=2)
        ttk.Label(diag_frame, text="Mode:", font=self.medium_font, width=14).pack(side=tk.LEFT, padx=2)
        self.mode_label = ttk.Label(diag_frame, text="PID", font=self.medium_font, width=8, anchor=tk.CENTER)
        self.mode_label.pack(side=tk.LEFT, padx=4)
        tk.Button(diag_frame, text="Toggle (d)", font=self.button_font, padx=6, pady=2,
                 command=lambda: self.serial_reader.send_command('d')).pack(side=tk.LEFT, padx=2)
        
        # Yaw PID Control (Rotation Control)
        yaw_frame = ttk.LabelFrame(parent, text="Yaw PID Control (Rotation)", padding="6")
        yaw_frame.pack(fill=tk.X, pady=3)
        
        self.create_param_control(yaw_frame, "Yaw Kp", 'y', 'Y', 'Kp_yaw', 0.5)
        self.create_param_control(yaw_frame, "Yaw Ki", 'u', 'U', 'Ki_yaw', 0.05)
        self.create_param_control(yaw_frame, "Yaw Kd", 'h', 'H', 'Kd_yaw', 0.05)
        
        yaw_toggle_frame = ttk.Frame(yaw_frame)
        yaw_toggle_frame.pack(fill=tk.X, pady=2)
        ttk.Label(yaw_toggle_frame, text="Yaw Control:", font=self.medium_font, width=14).pack(side=tk.LEFT, padx=2)
        self.yaw_control_label = ttk.Label(yaw_toggle_frame, text="ENABLED", font=self.medium_font, width=8, anchor=tk.CENTER)
        self.yaw_control_label.pack(side=tk.LEFT, padx=4)
        tk.Button(yaw_toggle_frame, text="Toggle (f)", font=self.button_font, padx=6, pady=2,
                 command=lambda: self.serial_reader.send_command('f')).pack(side=tk.LEFT, padx=2)
        
        # Velocity Control (Phase 1: Cascaded Control)
        velocity_frame = ttk.LabelFrame(parent, text="Velocity Control (Phase 1)", padding="6")
        velocity_frame.pack(fill=tk.X, pady=3)
        
        # Velocity Setpoint Control
        self.create_param_control(velocity_frame, "Vel Setpoint", '6', 'V', 'velocity_setpoint', 0.1)

        # Velocity loop enable/disable toggle
        vel_loop_frame = ttk.Frame(velocity_frame)
        vel_loop_frame.pack(fill=tk.X, pady=2)
        ttk.Label(vel_loop_frame, text="Vel Loop:", font=self.medium_font, width=14).pack(side=tk.LEFT, padx=2)
        self.velocity_loop_status_label = ttk.Label(vel_loop_frame, text="OFF", font=self.medium_font, width=8, anchor=tk.CENTER)
        self.velocity_loop_status_label.pack(side=tk.LEFT, padx=4)
        tk.Button(
            vel_loop_frame,
            text="Toggle (v)",
            font=self.button_font,
            padx=6,
            pady=2,
            command=lambda: self.serial_reader.send_command('v')
        ).pack(side=tk.LEFT, padx=2)
        
        # Current Velocity Display
        vel_display_frame = ttk.Frame(velocity_frame)
        vel_display_frame.pack(fill=tk.X, pady=2)
        ttk.Label(vel_display_frame, text="Current Vel:", font=self.medium_font, width=14).pack(side=tk.LEFT, padx=2)
        self.velocity_display_label = ttk.Label(vel_display_frame, text="0.00 m/s", font=self.medium_font, width=8, anchor=tk.CENTER)
        self.velocity_display_label.pack(side=tk.LEFT, padx=4)
        
        # Velocity Stop Button
        tk.Button(vel_display_frame, text="Stop (0)", font=self.button_font, padx=6, pady=2,
                 command=lambda: self.serial_reader.send_command('0')).pack(side=tk.LEFT, padx=2)
        
        # Velocity PID Tuning (P-only for initial tuning, Kd always 0)
        self.create_param_control(velocity_frame, "Vel Kp", 'w', 'W', 'Kp_vel', 0.05)
        self.create_param_control(velocity_frame, "Vel Ki", 'e', 'E', 'Ki_vel', 0.01)
        # Note: Keep Ki=0 for initial tuning (P-only). Vel Kd is always 0 (PI only controller)
        vel_kd_frame = ttk.Frame(velocity_frame)
        vel_kd_frame.pack(fill=tk.X, pady=2)
        ttk.Label(vel_kd_frame, text="Vel Kd:", font=self.medium_font, width=14).pack(side=tk.LEFT, padx=2)
        vel_kd_label = ttk.Label(vel_kd_frame, text="0.00 (PI)", font=self.medium_font, width=10, anchor=tk.CENTER)
        vel_kd_label.pack(side=tk.LEFT, padx=4)
        self.param_labels['Kd_vel'] = vel_kd_label  # Display only, not adjustable
        
        # Motor Settings
        motor_frame = ttk.LabelFrame(parent, text="Motor Settings", padding="6")
        motor_frame.pack(fill=tk.X, pady=3)
        
        self.create_param_control(motor_frame, "Max Current", 'm', 'M', 'max_current', 0.5)
        # Angle Setpoint: Target roll angle for balance (typically -3° to +3°, not necessarily 0°)
        self.create_param_control(motor_frame, "Angle Setpt", 'z', 'Z', 'angle_setpoint', 0.1)
        
        # Dither and IMU bus speed (test switches; both return to defaults at power-up)
        dither_frame = ttk.Frame(motor_frame)
        dither_frame.pack(fill=tk.X, pady=2)
        ttk.Label(dither_frame, text="Dither:", font=self.medium_font, width=14).pack(side=tk.LEFT, padx=2)
        self.dither_status_label = ttk.Label(dither_frame, text="--", font=self.medium_font, width=8, anchor=tk.CENTER)
        self.dither_status_label.pack(side=tk.LEFT, padx=4)
        tk.Button(dither_frame, text="Toggle (7)", font=self.button_font, padx=6, pady=2,
                 command=lambda: self.serial_reader.send_command('7')).pack(side=tk.LEFT, padx=2)

        # Calculated gain sets (disarmed only; not saved, so 'Load Settings' undoes them)
        gain_set_frame = ttk.Frame(motor_frame)
        gain_set_frame.pack(fill=tk.X, pady=2)
        ttk.Label(gain_set_frame, text="Gain Set:", font=self.medium_font, width=14).pack(side=tk.LEFT, padx=2)
        for text, key in (("Set A (1)", '1'), ("Set C (3)", '3')):
            tk.Button(gain_set_frame, text=text, font=self.button_font, padx=6, pady=2,
                     command=lambda k=key: self.load_gain_set(k)).pack(side=tk.LEFT, padx=2)

        # Position hold: returns to where it was armed (disarmed only, off at power-up)
        hold_frame = ttk.Frame(motor_frame)
        hold_frame.pack(fill=tk.X, pady=2)
        ttk.Label(hold_frame, text="Position Hold:", font=self.medium_font, width=14).pack(side=tk.LEFT, padx=2)
        self.position_hold_label = ttk.Label(hold_frame, text="--", font=self.medium_font, width=20, anchor=tk.CENTER)
        self.position_hold_label.pack(side=tk.LEFT, padx=4)
        tk.Button(hold_frame, text="Toggle (4)", font=self.button_font, padx=6, pady=2,
                 command=lambda: self.serial_reader.send_command('4')).pack(side=tk.LEFT, padx=2)

        # Wobble filter: keeps Kd from feeding the 22 Hz shake (on at power-up)
        wobble_frame = ttk.Frame(motor_frame)
        wobble_frame.pack(fill=tk.X, pady=2)
        ttk.Label(wobble_frame, text="Wobble Filter:", font=self.medium_font, width=14).pack(side=tk.LEFT, padx=2)
        self.wobble_status_label = ttk.Label(wobble_frame, text="--", font=self.medium_font, width=8, anchor=tk.CENTER)
        self.wobble_status_label.pack(side=tk.LEFT, padx=4)
        tk.Button(wobble_frame, text="Toggle (n)", font=self.button_font, padx=6, pady=2,
                 command=lambda: self.serial_reader.send_command('n')).pack(side=tk.LEFT, padx=2)

        # Shake filter: 25 Hz low-pass on the damping signal (always on, no switch)
        shake_frame = ttk.Frame(motor_frame)
        shake_frame.pack(fill=tk.X, pady=2)
        ttk.Label(shake_frame, text="Shake Filter:", font=self.medium_font, width=14).pack(side=tk.LEFT, padx=2)
        self.shake_status_label = ttk.Label(shake_frame, text="--", font=self.medium_font, width=8, anchor=tk.CENTER)
        self.shake_status_label.pack(side=tk.LEFT, padx=4)
        # Not sent automatically: firmware before 2026-12-29 20:53 uses 'q' as an on/off switch
        tk.Button(shake_frame, text="Check (q)", font=self.button_font, padx=6, pady=2,
                 command=lambda: self.serial_reader.send_command('q')).pack(side=tk.LEFT, padx=2)

        imu_bus_frame = ttk.Frame(motor_frame)
        imu_bus_frame.pack(fill=tk.X, pady=2)
        ttk.Label(imu_bus_frame, text="IMU Bus:", font=self.medium_font, width=14).pack(side=tk.LEFT, padx=2)
        self.imu_bus_status_label = ttk.Label(imu_bus_frame, text="--", font=self.medium_font, width=8, anchor=tk.CENTER)
        self.imu_bus_status_label.pack(side=tk.LEFT, padx=4)
        tk.Button(imu_bus_frame, text="100/400 (8)", font=self.button_font, padx=6, pady=2,
                 command=lambda: self.serial_reader.send_command('8')).pack(side=tk.LEFT, padx=2)
        self.imu_bus_stats_label = ttk.Label(motor_frame, text="", font=self.medium_font,
                                             wraplength=360, justify=tk.LEFT, anchor=tk.W)
        self.imu_bus_stats_label.pack(fill=tk.X, padx=3)

        # Wheel match: learns the left/right drag difference ('k' saves it)
        wheel_match_frame = ttk.Frame(motor_frame)
        wheel_match_frame.pack(fill=tk.X, pady=2)
        ttk.Label(wheel_match_frame, text="Wheel Match:", font=self.medium_font, width=14).pack(side=tk.LEFT, padx=2)
        self.wheel_match_status_label = ttk.Label(wheel_match_frame, text="--", font=self.medium_font, width=8, anchor=tk.CENTER)
        self.wheel_match_status_label.pack(side=tk.LEFT, padx=4)
        tk.Button(wheel_match_frame, text="Toggle (9)", font=self.button_font, padx=6, pady=2,
                 command=lambda: self.serial_reader.send_command('9')).pack(side=tk.LEFT, padx=2)
        tk.Button(wheel_match_frame, text="Forget (5)", font=self.button_font, padx=6, pady=2,
                 command=lambda: self.serial_reader.send_command('5')).pack(side=tk.LEFT, padx=2)
        self.wheel_match_stats_label = ttk.Label(motor_frame, text="", font=self.medium_font,
                                                 wraplength=360, justify=tk.LEFT, anchor=tk.W)
        self.wheel_match_stats_label.pack(fill=tk.X, padx=3)

        # 500 Hz recorder: records every armed run and saves itself after the motors stop
        rec_frame = ttk.Frame(motor_frame)
        rec_frame.pack(fill=tk.X, pady=2)
        ttk.Label(rec_frame, text="500 Hz Rec:", font=self.medium_font, width=14).pack(side=tk.LEFT, padx=2)
        tk.Button(rec_frame, text="Keep last 20 s", font=self.button_font, padx=6, pady=2,
                 command=lambda: self.serial_reader.send_command('#REC_HOLD\n')).pack(side=tk.LEFT, padx=2)
        tk.Button(rec_frame, text="Save", font=self.button_font, padx=6, pady=2,
                 command=lambda: self.serial_reader.send_command('#REC_GET\n')).pack(side=tk.LEFT, padx=2)
        self.rec_status_label = ttk.Label(motor_frame, text="", font=self.medium_font,
                                          wraplength=360, justify=tk.LEFT, anchor=tk.W)
        self.rec_status_label.pack(fill=tk.X, padx=3)

        # Motor output explicit containment controls (Stage 2) — status + full-width button row
        motor_out_frame = ttk.Frame(motor_frame)
        motor_out_frame.pack(fill=tk.X, pady=(4, 2))
        ttk.Label(motor_out_frame, text="Motor Output:", font=self.medium_font, width=14).pack(side=tk.LEFT, padx=2)
        self.motor_output_status_label = ttk.Label(motor_out_frame, text="UNKNOWN", foreground="gray", font=self.medium_font, width=10, anchor=tk.CENTER)
        self.motor_output_status_label.pack(side=tk.LEFT, padx=4)
        tk.Button(motor_out_frame, text="IMU Reset", font=self.button_font, padx=6, pady=1,
                 command=lambda: self.serial_reader.send_command('#IMU_RESET\n')).pack(side=tk.RIGHT, padx=2)

        motor_btn_row = ttk.Frame(motor_frame)
        motor_btn_row.pack(fill=tk.X, pady=(2, 3))
        tk.Button(motor_btn_row, text="ARM (#ARM)", font=self.button_font, padx=6, pady=2,
                 command=lambda: self.serial_reader.send_command('#ARM\n')).pack(side=tk.LEFT, padx=2, fill=tk.X, expand=True)
        tk.Button(motor_btn_row, text="DISARM", font=self.button_font, padx=6, pady=2,
                 command=lambda: self.serial_reader.send_command('#DISARM\n')).pack(side=tk.LEFT, padx=2, fill=tk.X, expand=True)
        tk.Button(motor_btn_row, text="CLEAR", font=self.button_font, padx=6, pady=2,
                 command=lambda: self.serial_reader.send_command('#CLEAR\n')).pack(side=tk.LEFT, padx=2, fill=tk.X, expand=True)
        tk.Button(motor_btn_row, text="KILL", font=self.button_font, padx=6, pady=2,
                 fg="white", bg="#b91c1c", activebackground="#991b1b", activeforeground="white",
                 command=lambda: self.serial_reader.send_command('#KILL\n')).pack(side=tk.LEFT, padx=2, fill=tk.X, expand=True)
        self._last_safety_event_shown = None
        self.safety_event_label = ttk.Label(
            motor_frame,
            text="Last Event: (none — motors boot DISARMED)",
            font=self.small_font if hasattr(self, 'small_font') else self.medium_font,
            foreground="gray",
            wraplength=360,
            justify=tk.LEFT,
            anchor=tk.W
        )
        self.safety_event_label.pack(fill=tk.X, padx=3, pady=(0, 3))

        # Raw Serial Cmd input (for smoke tests like 'o', '#VEL=0.', '#KILL', '#CLEAR', '#ARM')
        raw_frame = ttk.Frame(motor_frame)
        raw_frame.pack(fill=tk.X, pady=(2, 2))
        ttk.Label(raw_frame, text="Raw Cmd:", font=self.small_font).pack(side=tk.LEFT, padx=2)
        self.raw_cmd_var = tk.StringVar()
        raw_entry = ttk.Entry(raw_frame, textvariable=self.raw_cmd_var, font=self.default_font)
        raw_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)

        def _send_raw(_event=None):
            txt = self.raw_cmd_var.get()
            if not txt:
                return
            payload = (txt + "\n") if txt.startswith('#') and not txt.endswith('\n') else txt
            self.serial_reader.send_command(payload)
            self.show_status_message(f"Sent: {txt}", duration=2000, color="blue")
            self.raw_cmd_var.set("")

        raw_entry.bind("<Return>", _send_raw)
        tk.Button(raw_frame, text="Send", font=self.small_font, padx=6, pady=1,
                 command=_send_raw).pack(side=tk.LEFT, padx=2)
    
    def create_param_control(self, parent, label, dec_cmd, inc_cmd, param_key, step):
        """Create a parameter control row with compact, unclipped layout"""
        frame = ttk.Frame(parent)
        frame.pack(fill=tk.X, pady=2)
        
        # Label
        ttk.Label(frame, text=f"{label}:", font=self.medium_font, width=14).pack(side=tk.LEFT, padx=2)
        
        # Value display
        value_label = ttk.Label(frame, text="--", font=self.medium_font, width=8, anchor=tk.CENTER)
        value_label.pack(side=tk.LEFT, padx=4)
        self.param_labels[param_key] = value_label
        
        # Buttons - use tk.Button for reliable font/size control on all platforms
        btn_font = (self.button_font[0], self.button_font[1] + 1)
        if dec_cmd:
            tk.Button(frame, text=" ▼ ", font=btn_font, padx=6, pady=1,
                     command=lambda: self.adjust_param(dec_cmd, param_key, -step)).pack(side=tk.LEFT, padx=2)
        else:
            ttk.Label(frame, text="", width=4).pack(side=tk.LEFT, padx=2)
        
        if inc_cmd:
            tk.Button(frame, text=" ▲ ", font=btn_font, padx=6, pady=1,
                     command=lambda: self.adjust_param(inc_cmd, param_key, step)).pack(side=tk.LEFT, padx=2)
    
    def adjust_param(self, cmd, param_key, step):
        """Adjust a parameter"""
        if self.serial_reader.connected:
            # Get current value before change
            data = self.serial_reader.get_data()
            old_value = data['tuning'].get(param_key, 0)
            
            # Send command
            self.serial_reader.send_command(cmd)
            
            # Show status message
            param_name = param_key.replace('_', ' ').title()
            direction = "increased" if step > 0 else "decreased"
            self.show_status_message(f"{param_name} {direction}...", duration=2000)
            
            # Note: Actual value will be updated from serial response
    
    def toggle_fine_adjust(self):
        """Toggle fine adjustment mode in firmware; checkbox state is updated from firmware response."""
        if self.serial_reader.connected:
            self.serial_reader.send_command('t')
            self.show_status_message("Fine Adjust toggled (wait for robot)", duration=1500, color="blue")
            # Do not flip self.fine_adjust_state here; update_display will set it from "Fine Adjust: ON/OFF" parse
    
    def refresh_devices(self):
        """Refresh list of available devices"""
        previous_selection = self.device_var.get()
        devices = self.serial_reader.find_devices()
        # Get device info from SerialReader
        self.device_info = getattr(self.serial_reader, 'device_info', {})
        
        # Create display list with friendly names
        display_values = []
        for device in devices:
            if device in self.device_info:
                display_values.append(self.device_info[device])
            else:
                display_values.append(device)
        
        self.device_combo['values'] = display_values
        
        # Store mapping of display name to device path
        self.device_map = {display: device for device, display in zip(devices, display_values)}
        
        if not devices:
            self.device_var.set('')
            return

        # Keep current selection if still present; otherwise auto-select best-ranked (index 0)
        if previous_selection in display_values:
            self.device_var.set(previous_selection)
        else:
            self.device_combo.current(0)
        self._on_device_selected()
    
    def _on_device_selected(self, event=None):
        """Handle device selection - update tooltip or status"""
        selection = self.device_var.get()
        if selection in self.device_map:
            device_path = self.device_map[selection]
            # Could add tooltip here if needed
            pass
    
    def toggle_connection(self):
        """Connect or disconnect"""
        if self.serial_reader.connected:
            if not self.confirm_leave_robot("Disconnect"):
                return
            self.serial_reader.disconnect()
            self.connect_btn.config(text="Connect", bg="SystemButtonFace")
            self.status_label.config(text="Disconnected", foreground="red")
            self.log_status_label.config(text="Logging: OFF", foreground="gray")
        else:
            display_name = self.device_var.get()
            if not display_name:
                messagebox.showerror("Error", "Please select a device")
                return
            
            # Get actual device path from display name
            if display_name in self.device_map:
                device = self.device_map[display_name]
            else:
                # Fallback: try to extract device path from display name
                # Format might be "Teensy usb3/3-1 - /dev/ttyS4"
                if " - " in display_name:
                    device = display_name.split(" - ")[-1]
                else:
                    device = display_name
            
            if self.serial_reader.connect(device):
                self.connect_btn.config(text="Disconnect", bg="#ffcccc")
                self.status_label.config(text="Connected", foreground="green")
                # Update logging status
                if self.serial_reader.log_enabled and self.serial_reader.log_file:
                    log_file = os.path.basename(self.serial_reader.get_log_filename())
                    self.log_status_label.config(text=f"Logging: ON ({log_file})", foreground="green")
                else:
                    self.log_status_label.config(text="Logging: OFF", foreground="gray")
                # Force stream ON (!), then SYNC (@).
                # Reader thread is already draining; give '!' time to flush TX + ACK
                # before asking for SYNC (was often lost in the old TX backlog).
                time.sleep(0.05)
                self.serial_reader.send_command('!')
                time.sleep(0.2)
                self.serial_reader.send_command('@')
                self.show_status_message("Stream ON + syncing…", duration=2500, color="blue")
    
    def confirm_leave_robot(self, action):
        """Ask before losing contact with an armed robot. Returns True if it is OK to go ahead.

        Leaving does not disarm it, and disarming makes it fall, so the choice is the user's.
        """
        if self.serial_reader.get_data()['tuning'].get('motor_output_enabled') is not True:
            return True
        choice = messagebox.askyesnocancel(
            "Robot is still armed",
            "The robot is still ARMED. It keeps balancing after you leave, and you can't stop it from here.\n\n"
            f"Yes: disarm, then {action.lower()}. HOLD THE ROBOT FIRST, it will fall.\n"
            f"No: {action.lower()} and leave it balancing.\n"
            "Cancel: go back.",
            icon='warning', default='cancel')
        if choice is None:
            return False
        if choice is False:
            return True
        self.serial_reader.send_command('#DISARM\n')
        deadline = time.time() + 1.5
        while time.time() < deadline:
            if self.serial_reader.get_data()['tuning'].get('motor_output_enabled') is False:
                return True
            time.sleep(0.05)
        messagebox.showerror("Not disarmed", "The robot did not confirm that it disarmed. Staying connected.\n\n"
                             "Hold the robot and press KILL, or switch off the battery.")
        return False

    def toggle_logging(self):
        """Toggle logging on/off"""
        enabled = self.serial_reader.toggle_logging()
        if enabled and self.serial_reader.connected:
            log_file = os.path.basename(self.serial_reader.get_log_filename())
            self.log_status_label.config(text=f"Logging: ON ({log_file})", foreground="green")
        else:
            self.log_status_label.config(text="Logging: OFF", foreground="gray")
    
    def open_log_folder(self):
        """Open the logs folder in file manager"""
        import subprocess
        import platform
        
        if not os.path.exists(self.log_dir):
            messagebox.showinfo("No Logs", "Logs folder doesn't exist yet. Connect to robot to start logging.")
            return
        
        try:
            if platform.system() == "Windows":
                os.startfile(self.log_dir)
            elif platform.system() == "Darwin":  # macOS
                subprocess.run(["open", self.log_dir])
            else:  # Linux
                subprocess.run(["xdg-open", self.log_dir])
        except Exception as e:
            messagebox.showerror("Error", f"Could not open log folder:\n{str(e)}\n\nLogs are in: {self.log_dir}")
    
    def show_tuning_values(self):
        """Show all tuning values"""
        if self.serial_reader.connected:
            self.serial_reader.send_command('x')
        else:
            messagebox.showinfo("Not Connected", "Please connect to robot first")
    
    def load_gain_set(self, key):
        """Load a gain set, then refresh every displayed gain from the robot."""
        self.serial_reader.send_command(key)
        self.serial_reader.send_command('@')

    def sync_params(self):
        """Request parameter sync from firmware to update GUI with actual values"""
        if self.serial_reader.connected:
            self.serial_reader.request_sync()
            self.show_status_message("📡 Syncing parameters from firmware...", duration=2000, color="blue")
        else:
            messagebox.showinfo("Not Connected", "Please connect to robot first")
    
    def show_help(self):
        """Show help dialog"""
        help_text = """Keyboard Shortcuts (also work in GUI):
        
Angle PID (Balance):
  p/P - Decrease/Increase Kp
  i/I - Decrease/Increase Ki
  j/D - Decrease/Increase Kd (smaller step when Fine Adjust ON; NOTE: 'd' = diagnostic mode)
  a/A - Decrease/Increase Filter Alpha (0=max smooth, 1=no filter)

Velocity Control (Phase 1 Cascaded):
  v - Toggle Velocity Loop ON/OFF
  6/V - Decrease/Increase Velocity Setpoint (m/s)
  w/W - Decrease/Increase Velocity Kp
  e/E - Decrease/Increase Velocity Ki
  r/R - Velocity Kd (disabled - PI only controller, always 0)
  0 - Stop (set velocity setpoint to 0.0)

Yaw PID (Rotation):
  y/Y - Decrease/Increase Yaw Kp
  u/U - Decrease/Increase Yaw Ki
  h/H - Decrease/Increase Yaw Kd
  f/F - Toggle yaw control on/off

Motor Settings:
  m/M - Decrease/Increase Max Current
  z/Z - Decrease/Increase Angle Setpoint
  t/T - Toggle Fine Adjust (smaller steps for all ↑/↓ params when ON)

Save/Load Settings:
  k/K - Save settings to EEPROM
  g/G - Load settings from EEPROM

Other:
  d - Toggle diagnostic mode
  o - Toggle motor output ON/OFF (dry-run)
  x/X - Show all tuning values
  @ - Sync GUI with firmware parameters
  SPACE - Pause/Resume data stream
  l/L - Start logging
  s/S - Stop logging
  b/B - Download log data (when data available)

GUI Features:
  • Auto-syncs parameters on connect
  • "Sync Params" button to manually refresh
"""
        messagebox.showinfo("Help", help_text)
    
    def start_updates(self):
        """Start the update loop"""
        self.update_display()
        self.update_job = self.root.after(UPDATE_INTERVAL_MS, self.start_updates)
    
    def update_display(self):
        """Update all display elements"""
        data = self.serial_reader.get_data()
        
        # Update connection status (medium font)
        if data['connected']:
            time_since_update = time.time() - data['last_update']
            if data['last_update'] > 0 and time_since_update > 1.0:
                self.status_label.config(text="Connected (No Data)", foreground="orange", font=self.medium_font)
            else:
                self.status_label.config(text="Connected", foreground="green", font=self.medium_font)
            
            # Update logging status
            if self.serial_reader.log_enabled and self.serial_reader.log_file:
                log_file = os.path.basename(self.serial_reader.get_log_filename())
                self.log_status_label.config(text=f"Logging: ON ({log_file})", foreground="green", font=self.medium_font)
            else:
                self.log_status_label.config(text="Logging: OFF", foreground="gray", font=self.medium_font)
        else:
            self.status_label.config(text="Disconnected", foreground="red", font=self.medium_font)
            self.log_status_label.config(text="Logging: OFF", foreground="gray", font=self.medium_font)
        
        # Update IMU data (larger, more readable)
        imu = data['imu']
        self.roll_label.config(text=f"{imu['roll']:.2f}°", font=self.large_font)
        self.pitch_label.config(text=f"{imu['pitch']:.2f}°", font=self.large_font)
        self.yaw_label.config(text=f"{imu['yaw']:.2f}°", font=self.large_font)
        
        balance_color = "green" if imu['balance_status'] == 'OK' else "red"
        self.balance_label.config(text=f"{imu['balance_status']}", foreground=balance_color, font=self.large_font)
        
        # Update setpoint info (show target vs current with error)
        tuning = data['tuning']
        base_setpoint = tuning.get('angle_setpoint', 0.0)
        drive_offset = tuning.get('drive_offset', 0.0)
        active_setpoint = base_setpoint + drive_offset
        roll = imu['roll']
        error = roll - active_setpoint
        if hasattr(self, 'setpoint_info_label'):
            # Color code: green if error < 0.5°, yellow if < 1.0°, red if > 1.0°
            if abs(error) < 0.5:
                error_color = "green"
            elif abs(error) < 1.0:
                error_color = "orange"
            else:
                error_color = "red"
            self.setpoint_info_label.config(
                text=f"{active_setpoint:.2f}° (err: {error:+.2f}°)", 
                font=self.medium_font,
                foreground=error_color
            )
        
        # Update velocity display
        if hasattr(self, 'velocity_display_label'):
            velocity_actual = imu.get('velocity_actual', 0.0)
            velocity_setpoint = tuning.get('velocity_setpoint', 0.0)
            # Color code: green if close to setpoint, yellow if moderate error, red if large error
            if abs(velocity_actual - velocity_setpoint) < 0.05:
                vel_color = "green"
            elif abs(velocity_actual - velocity_setpoint) < 0.15:
                vel_color = "orange"
            else:
                vel_color = "red"
            self.velocity_display_label.config(
                text=f"{velocity_actual:.2f} m/s",
                foreground=vel_color,
                font=self.medium_font
            )

        # Update drive mode indicator
        if hasattr(self, 'drive_mode_label'):
            if abs(drive_offset) < 0.01:
                drive_text = "STOP"
                drive_color = "gray"
            elif drive_offset > 0:
                drive_text = "FORWARD"
                drive_color = "green"
            else:
                drive_text = "BACK"
                drive_color = "orange"
            self.drive_mode_label.config(text=drive_text, foreground=drive_color, font=self.medium_font)
        
        # Update communication stats (medium font)
        comm = data['comm']
        if comm['imu_hz'] > 0:
            self.imu_comm_label.config(text=f"IMU: {comm['imu_hz']:.0f} Hz ({comm['imu_rate']:.1f}%)", font=self.medium_font)
        else:
            self.imu_comm_label.config(text="IMU: -- Hz (--%)", font=self.medium_font)
        
        if comm['vesc_hz'] > 0:
            self.vesc_comm_label.config(text=f"VESC: {comm['vesc_hz']:.0f} Hz ({comm['vesc_rate']:.1f}%)", font=self.medium_font)
        else:
            self.vesc_comm_label.config(text="VESC: -- Hz (--%)", font=self.medium_font)
        
        # Update tuning parameter labels (large font for readability)
        # Also provide visual feedback when values change
        tuning = data['tuning']
        for key, label in self.param_labels.items():
            value = tuning.get(key, 0)
            old_value = self.last_param_values.get(key, None)
            
            # Format value based on type
            # Note: Kd_vel is always 0 (PI only controller) - display as fixed value
            if key == 'Kd_vel':
                formatted = "0.00 (PI only)"  # Always 0, show as fixed
            elif key in ['Kp_angle', 'Ki_angle', 'Kd_angle', 'Kp_vel', 'Ki_vel', 'Kp', 'Ki', 'Kp_yaw', 'Ki_yaw', 'angle_filter_alpha', 'vel_scale']:
                formatted = f"{value:.2f}"
            elif key in ['Kd', 'Kd_yaw']:
                formatted = f"{value:.3f}"
            elif key in ['max_current']:
                formatted = f"{value:.1f}A"
            elif key in ['angle_setpoint', 'drive_offset']:
                formatted = f"{value:.2f}°"
            elif key == 'deadband':
                formatted = f"{value:.2f}°"
            else:
                formatted = f"{value:.3f}"
            
            # Update label
            label.config(text=formatted, font=self.large_font)
            
            # Visual feedback: highlight if value changed
            if old_value is not None and abs(value - old_value) > 0.001:
                # Value changed - briefly highlight in yellow
                label.config(background="yellow", foreground="black")
                # Reset color after 500ms (use system default background)
                self.root.after(500, lambda l=label: l.config(background="", foreground="black"))
                
                # Show confirmation message
                param_name = key.replace('_', ' ').title()
                self.show_status_message(f"✓ {param_name} updated: {formatted}", duration=2000, color="green")
            
            # Store current value for next comparison
            self.last_param_values[key] = value
        
        # Update mode label from parsed IMU data stream
        if hasattr(self, 'mode_label'):
            mode_text = imu.get('control_mode', 'PID')
            mode_color = "red" if mode_text == "DIAG" else "black"
            self.mode_label.config(text=mode_text, foreground=mode_color)
        
        # Update yaw control label
        if hasattr(self, 'yaw_control_label'):
            yaw_enabled = tuning.get('yaw_control_enabled', True)
            yaw_text = "ENABLED" if yaw_enabled else "DISABLED"
            yaw_color = "green" if yaw_enabled else "red"
            self.yaw_control_label.config(text=yaw_text, foreground=yaw_color)
        
        # Update velocity loop status (ON/OFF)
        if hasattr(self, 'velocity_loop_status_label'):
            use_vel_loop = tuning.get('use_vel_loop', False)
            vel_loop_text = "ON" if use_vel_loop else "OFF"
            vel_loop_color = "green" if use_vel_loop else "gray"
            self.velocity_loop_status_label.config(text=vel_loop_text, foreground=vel_loop_color)

        # Update dither and IMU bus readouts
        if hasattr(self, 'dither_status_label'):
            dither_amp = tuning.get('dither_amp')
            if dither_amp is not None:
                self.dither_status_label.config(text="ON" if dither_amp > 0 else "OFF",
                                                foreground="green" if dither_amp > 0 else "gray")
        if hasattr(self, 'wobble_status_label'):
            wobble = tuning.get('wobble_filter')
            if wobble is not None:
                self.wobble_status_label.config(text="ON" if wobble else "OFF",
                                                foreground="green" if wobble else "gray")
        if hasattr(self, 'shake_status_label'):
            shake = tuning.get('shake_filter')
            if shake is not None:
                hz = tuning.get('shake_filter_hz')
                self.shake_status_label.config(text=(f"ON {hz} Hz" if hz else "ON") if shake else "OFF",
                                               foreground="green" if shake else "gray")
        if hasattr(self, 'imu_bus_status_label'):
            bus = tuning.get('imu_bus')
            if bus:
                faults = bus.get('bad', 0) + bus.get('resets', 0) + bus.get('timeouts', 0)
                self.imu_bus_status_label.config(text=f"{bus.get('khz', 0):.0f} kHz")
                self.imu_bus_stats_label.config(
                    text=(f"IMU {bus.get('rv', 0):.0f}/s, gyro {bus.get('gyro', 0):.0f}/s, "
                          f"busy {bus.get('busy', 0):.0f}%, empty {bus.get('empty', 0):.0f}, "
                          f"faults {faults:.0f}"),
                    foreground="red" if faults else "black")

        if hasattr(self, 'wheel_match_status_label'):
            wheels = tuning.get('wheels')
            if wheels:
                if 'hold' in wheels:
                    hold_on = bool(wheels['hold'])
                    self.position_hold_label.config(
                        text=f"ON, off by {wheels.get('posErr', 0):+.2f} m" if hold_on else "OFF",
                        foreground="green" if hold_on else "gray")
                match_on = bool(wheels.get('match', 0))
                self.wheel_match_status_label.config(text="ON" if match_on else "OFF",
                                                     foreground="green" if match_on else "gray")
                self.wheel_match_stats_label.config(
                    text=(f"Learned {wheels.get('trim', 0):+.3f} A, applying {wheels.get('diff', 0):+.3f} A, "
                          f"updates L {wheels.get('hzL', 0):.0f}/s R {wheels.get('hzR', 0):.0f}/s"))

        if hasattr(self, 'rec_status_label'):
            if self.serial_reader.recording.take_ready():
                self.serial_reader.send_command('#REC_GET\n')
            self.rec_status_label.config(text=self.serial_reader.recording.status)

        # Update motor output status from authoritative Arm:0/1 / ENABLED / DISABLED (UNKNOWN until reported)
        if hasattr(self, 'motor_output_status_label'):
            motor_enabled = tuning.get('motor_output_enabled', None)
            if motor_enabled != self._last_arm_status_shown:
                self._last_arm_status_shown = motor_enabled
                if motor_enabled is True:
                    self.motor_output_status_label.config(text="ENABLED", foreground="green")
                elif motor_enabled is False:
                    self.motor_output_status_label.config(text="DISABLED", foreground="orange")
                else:
                    self.motor_output_status_label.config(text="UNKNOWN", foreground="gray")

        # Update last safety/IMU_DIAG event label only when text changes (zero steady-state Tk overhead)
        if hasattr(self, 'safety_event_label'):
            event_text = data.get('last_safety_event') or ""
            if event_text != self._last_safety_event_shown:
                self._last_safety_event_shown = event_text
                if event_text:
                    is_fault = (event_text.startswith('IMU_DIAG:') or
                                'REJECTED' in event_text or
                                'VELOCITY LOOP OFF' in event_text or
                                'BATTERY LOW' in event_text or
                                'LATCH' in event_text or
                                'STALL' in event_text or
                                'LOST' in event_text or
                                'STALE' in event_text or
                                'KILL' in event_text)
                    self.safety_event_label.config(
                        text=f"Last Event: {event_text}",
                        foreground="#b91c1c" if is_fault else "#15803d"
                    )
                else:
                    self.safety_event_label.config(
                        text="Last Event: (none — motors boot DISARMED)",
                        foreground="gray"
                    )
        
        # Sync fine adjust checkbox with firmware state
        if hasattr(self, 'fine_adjust_enabled'):
            firmware_fine = tuning.get('fine_adjust', self.fine_adjust_state)
            if isinstance(firmware_fine, bool) and firmware_fine != self.fine_adjust_state:
                self.fine_adjust_state = firmware_fine
                self.fine_adjust_enabled.set(firmware_fine)
        
        # Update control direction labels
        if hasattr(self, 'roll_sign_label'):
            roll_status = "INVERTED" if data.get('roll_sign_inverted', False) else "NORMAL"
            self.roll_sign_label.config(text=roll_status, font=self.medium_font)
        
        if hasattr(self, 'motor_dir_label'):
            motor_status = "SWAPPED" if data.get('motor_directions_swapped', True) else "ORIGINAL"
            self.motor_dir_label.config(text=motor_status, font=self.medium_font)
        
        # Plot independently at 5 Hz. Labels still consume the newest state at
        # 20 Hz, but expensive Matplotlib rendering cannot starve serial reads.
        plot_data = data['plot']
        now = time.monotonic()
        plot_due = (
            now - self.last_plot_update_time
            >= PLOT_UPDATE_INTERVAL_MS / 1000.0
        )
        if plot_due and plot_data['time']:
            self.last_plot_update_time = now
            self.line_roll.set_data(plot_data['time'], plot_data['roll'])
            self.line_pitch.set_data(plot_data['time'], plot_data['pitch'])
            self.line_current.set_data(plot_data['time'], plot_data['current'])
            
            if len(plot_data['time']) > 0:
                t_max = max(plot_data['time'])
                t_min = max(0, t_max - 10)
                self.ax.set_xlim(t_min, t_max + 1)
                
                # Auto-scale Y axis based on data
                all_data = plot_data['roll'] + plot_data['pitch'] + plot_data['current']
                if all_data:
                    y_min = min(all_data) - 2
                    y_max = max(all_data) + 2
                    self.ax.set_ylim(y_min, y_max)
            
            self.canvas.draw_idle()
    
    def show_status_message(self, message, duration=2000, color="gray"):
        """Show a temporary status message"""
        # Cancel any existing timeout
        if self.status_msg_timeout:
            self.root.after_cancel(self.status_msg_timeout)
        
        # Show message
        self.status_msg_label.config(text=message, foreground=color)
        
        # Clear after duration
        self.status_msg_timeout = self.root.after(duration, lambda: self.status_msg_label.config(text="", foreground="gray"))


def detect_scale_factor(root):
    """Detect display scale factor for HiDPI support.
    
    On Linux with fractional scaling (e.g. Ubuntu 200%), tkinter often ignores
    the system DPI and renders everything tiny. This detects the real situation
    and returns a multiplier for fonts/geometry.
    """
    import platform
    system = platform.system()
    
    try:
        # Get tkinter's idea of screen DPI (default ~96 on Linux, ~72 on macOS)
        screen_dpi = root.winfo_fpixels('1i')
        screen_w = root.winfo_screenwidth()
        screen_h = root.winfo_screenheight()
        
        # On Linux, check for Xft.dpi or GDK_SCALE environment variables
        if system == "Linux":
            # Method 1: Check GDK_SCALE (set by GNOME/Ubuntu scaling)
            gdk_scale = os.environ.get('GDK_SCALE', '')
            if gdk_scale:
                try:
                    return float(gdk_scale)
                except ValueError:
                    pass
            
            # Method 2: Check Xft.dpi via xrdb (common on Ubuntu with scaling)
            try:
                import subprocess
                result = subprocess.run(['xrdb', '-query'], capture_output=True, text=True, timeout=2)
                for line in result.stdout.splitlines():
                    if 'Xft.dpi' in line:
                        xft_dpi = float(line.split(':')[1].strip())
                        # Standard DPI is 96; if Xft.dpi is e.g. 192, scale = 2.0
                        if xft_dpi > 120:
                            return xft_dpi / 96.0
            except Exception:
                pass
            
            # Method 3: Heuristic from screen resolution
            # A 3840x2400 display at 200% reports logical 1920x1200 to apps
            # But if we see the physical resolution is very high, scale up
            if screen_dpi > 120:
                return screen_dpi / 96.0
            
            # Method 4: Check if physical resolution is much larger than expected
            # for the reported screen size (catches Wayland scaling)
            try:
                phys_w = root.winfo_screenmmwidth()
                if phys_w > 0:
                    real_dpi = screen_w / (phys_w / 25.4)
                    if real_dpi > 140:  # HiDPI threshold
                        return max(1.0, real_dpi / 96.0)
            except Exception:
                pass
        
        elif system == "Windows":
            # Windows usually handles DPI scaling via ctypes
            try:
                import ctypes
                ctypes.windll.shcore.SetProcessDpiAwareness(1)
                # Re-query after setting awareness
                screen_dpi = root.winfo_fpixels('1i')
                if screen_dpi > 120:
                    return screen_dpi / 96.0
            except Exception:
                pass
        
        # Default: use tkinter's reported DPI if it suggests scaling
        if screen_dpi > 120:
            return screen_dpi / 96.0
        
    except Exception:
        pass
    
    return 1.0  # No scaling needed


def main():
    import argparse
    parser = argparse.ArgumentParser(description='Robot Tuning GUI - Self-Balancing Robot')
    parser.add_argument(
        '--scale', type=float, default=None,
        help='UI scale factor for font/widget sizes (e.g. 0.75 smaller, 1.5 larger). '
             'Default: auto-detect via HiDPI detection. '
             'Try 0.75 if GUI is too large on Linux, 1.5 if too small on Windows.'
    )
    args = parser.parse_args()

    root = tk.Tk()

    ui_scale = 1.0
    if args.scale is not None:
        ui_scale = args.scale
        print(f"UI scale override: {ui_scale:.2f}x (--scale flag)")
    else:
        # Auto-detect HiDPI and apply to tk's internal scaling
        scale = detect_scale_factor(root)
        if scale > 1.2:
            current_scaling = root.tk.call('tk', 'scaling')
            root.tk.call('tk', 'scaling', current_scaling * scale)
            print(f"HiDPI detected: scale={scale:.1f}x, tk scaling={current_scaling:.1f} -> {current_scaling * scale:.1f}")

    app = RobotTuningGUI(root, scale=ui_scale)
    
    # Ensure proper cleanup on window close
    def on_closing():
        """Handle window close event"""
        if app.serial_reader.connected:
            if not app.confirm_leave_robot("Close"):
                return
            app.serial_reader.disconnect()
        root.destroy()
    
    root.protocol("WM_DELETE_WINDOW", on_closing)
    root.mainloop()


if __name__ == "__main__":
    main()

