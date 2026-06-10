#!/usr/bin/env python3
"""
Master server for Jetson.
Runs camera preview/snapshot services, the motor control server, and the IMU logger in one process.

Usage: 
    python3 master_server.py
"""
import csv
import json
import math
import os
import socket
import struct
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime

import cv2
import numpy as np

BASE_DIR = os.path.dirname(__file__)
CAM_DIR = BASE_DIR
IMU_DIR = BASE_DIR
IMU_DATA_DIR = os.path.join(BASE_DIR, "imu_data")
IMU_LOGGER_SRC = os.path.join(BASE_DIR, "imu_logger.c")
IMU_LOGGER_BIN = os.path.join(BASE_DIR, "imu_logger")
IMU_LOGGER_LOCK = threading.Lock()
IMU_LOGGER_PROCESS = None

if BASE_DIR not in sys.path:
    sys.path.insert(0, BASE_DIR)

import read_cervo_pos as read_cervo_pos

try:
    import serial
    _serial_available = True
except ImportError:
    _serial_available = False

# ------------------------- Camera configuration -------------------------
CAMERA_PORT_0 = 9999     # cam0 (sensor-id=0) preview
SNAPSHOT_PORT_0 = 9998   # cam0 snapshot
CAMERA_PORT_1 = 9994     # cam1 (sensor-id=1) preview
SNAPSHOT_PORT_1 = 9993   # cam1 snapshot
JPEG_QUALITY = 100

# ------------------------- Twerk configuration -------------------------
TWERKING = threading.Event()
TWERK_STOP = threading.Event()
TWERK_THREAD = None
TWERK_UP_PERCENT = 75.0
TWERK_DOWN_PERCENT = 0.0
TWERK_STEP_MS = 300
TWERK_FRONT_PERCENT = 0.0

# ------------------------- Motor configuration -------------------------
MOTOR_PORT = 9996
COMMAND_PORT = 9997
SERIAL_PORT = "/dev/ttyTHS1"
BAUD = 9600
HZ = 40
SERIAL_LOCK = threading.Lock()
WALKING = threading.Event()
WALK_STOP = threading.Event()
WALK_THREAD = None
SHUTDOWN = threading.Event()
STRIDE = 1 

SCALE = 1000 / 240  # PWM per degree (~4.167) for motors

# +1 = normal direction, -1 = physically reversed (flip if servo moves opposite to sim)
DIR = {
    1:  -1,   # FL HipRoll
    2:  1,   # FL Theta1
    3:  1,   # FL Theta2
    4:  -1,   # FR HipRoll  ← flip if wrong
    5:  -1,   # FR Theta1   ← flip if wrong
    6:  -1,   # FR Theta2   ← flip if wrong
    7:  +1,   # BL HipRoll
    8:  +1,   # BL Theta1
    9:  +1,   # BL Theta2
    10: +1,   # BR HipRoll  ← flip if wrong
    11: -1,   # BR Theta1   ← flip if wrong
    12: -1,   # BR Theta2   ← flip if wrong
}

# array_index: (servo_id, sim_min_deg, sim_max_deg)
# Per leg layout: [HipRoll=0, Theta1=1, Theta2=2]
_SERVO_MAP = {
    0:  (1,  -20.0,  20.0),   # FL HipRoll
    1:  (3,  -185.0, 20.0),   # FL Theta1
    2:  (2,  -185.0, 20.0),   # FL Theta2
    3:  (4,  -20.0,  20.0),   # FR HipRoll
    4:  (5,  -185.0, 20.0),   # FR Theta1
    5:  (6,  -185.0, 20.0),   # FR Theta2
    6:  (7,  -20.0,  20.0),   # BL HipRoll
    7:  (8,  -185.0, 20.0),   # BL Theta1
    8:  (9,  -185.0, 20.0),   # BL Theta2
    9:  (10, -20.0,  20.0),   # BR HipRoll
    10: (11, -185.0, 20.0),   # BR Theta1
    11: (12, -185.0, 20.0),   # BR Theta2
}

# Gait CSV files should have columns: 
#   Percent_para: percentage of the gait cycle
#   PWM_t1: PWM value for theta1 servo
#   PWM_t2: PWM value for theta2 servo
GAIT_FILES = {
    "front_left": "./csv_cut/gait_optimization_output_front_left.csv",
    "front_right": "./csv_cut/gait_optimization_output_front_right.csv",
    "back_left": "./csv_cut/gait_optimization_output_back_left.csv",
    "back_right": "./csv_cut/gait_optimization_output_back_right.csv",
}

GAIT_BASE_DIRS = [
    os.path.join(BASE_DIR, "csv_full"),
    os.path.join(BASE_DIR, "csv_cut"),
    BASE_DIR,
]


for _candidate in GAIT_BASE_DIRS:
    if os.path.isdir(_candidate):
        GAIT_BASE_DIR = _candidate
        break
else:
    GAIT_BASE_DIR = BASE_DIR

# IMPORTANT
# the leg servo ids that match to theta 1 and 2, without this the gait cycles won't work correctly
LEG_SERVO_IDS = {
    "front_left": {"theta1": 2, "theta2": 3},
    "front_right": {"theta1": 5, "theta2": 6},
    "back_left": {"theta1": 8, "theta2": 9},
    "back_right": {"theta1": 12, "theta2": 11},
}


# ------------------------- Camera server -------------------------

# def gst_pipeline(sensor_id):
#     return (
#         f"nvarguscamerasrc sensor-id={sensor_id} ! "
#         "video/x-raw(memory:NVMM),width=1640,height=1232,framerate=30/1 ! "
#         "nvvidconv ! video/x-raw,format=GRAY8 ! "
#         "appsink drop=1"
#     )
def gst_pipeline(sensor_id):
    return (
        f"nvarguscamerasrc sensor-id={sensor_id} "
        "aelock=true "
        "awblock=true "
        "exposuretimerange=\"30000000 30000000\" "
        "gainrange=\"1 1\" "
        "ispdigitalgainrange=\"1 1\" "
        "tnr-mode=0 "
        "ee-mode=0 "
        "! video/x-raw(memory:NVMM),width=1640,height=1232,framerate=30/1 "
        "! nvvidconv "
        "! video/x-raw,format=GRAY8 "
        "! appsink drop=1 max-buffers=1 sync=false"
    )


cap0 = cv2.VideoCapture(gst_pipeline(0), cv2.CAP_GSTREAMER)
cap1 = cv2.VideoCapture(gst_pipeline(1), cv2.CAP_GSTREAMER)

if not cap0.isOpened():
    print("[CAM0] WARNING: Could not open sensor-id=0")
else:
    print("[CAM0] Opened sensor-id=0")

if not cap1.isOpened():
    print("[CAM1] WARNING: Could not open sensor-id=1")
else:
    print("[CAM1] Opened sensor-id=1")

_cam_state = {
    0: {
        "cap": cap0,
        "lock": threading.Lock(),
        "preview_frame": None,
        "preview_ts_ns": None,
        "raw_history": deque(maxlen=100),
        "label": "cam0",
    },
    1: {
        "cap": cap1,
        "lock": threading.Lock(),
        "preview_frame": None,
        "preview_ts_ns": None,
        "raw_history": deque(maxlen=100),
        "label": "cam1",
    },
}


def capture_loop(state):
    cap = state["cap"]
    lock = state["lock"]
    label = state["label"]
    encode_params = [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]
    fail_count = 0
    frame_count = 0
    last_log = time.time()
    while True:
        ret, img = cap.read()
        if ret:
            fail_count = 0
            frame_count += 1
            ts_ns = time.time_ns()
            preview = cv2.resize(img, (640, 480))
            ok, buf = cv2.imencode('.jpg', preview, encode_params)
            if ok:
                with lock:
                    state["preview_frame"] = buf.tobytes()
                    state["preview_ts_ns"] = ts_ns
                    state["raw_history"].append((ts_ns, img.copy()))
        else:
            fail_count += 1
            if fail_count == 1 or fail_count % 100 == 0:
                print(f"[{label.upper()}] cap.read() failed (count={fail_count})")
            time.sleep(0.01)
        now = time.time()
        if now - last_log >= 5.0:
            print(f"[{label.upper()}] frames captured in last 5s: {frame_count}")
            frame_count = 0
            last_log = now


def preview_client_loop(conn, addr, state):
    label = state["label"]
    lock = state["lock"]
    print(f"[NET] Client connected: {addr} ({label})")
    try:
        while True:
            with lock:
                data = state["preview_frame"]
                ts_ns = state["preview_ts_ns"]
            if data is None:
                time.sleep(0.01)
                continue
            try:
                if ts_ns is None:
                    payload = data
                else:
                    payload = struct.pack('>Q', ts_ns) + data
                conn.sendall(struct.pack('>I', len(payload)) + payload)
            except OSError:
                break
            time.sleep(1.0 / 30)
    finally:
        print(f"[NET] Client disconnected: {addr} ({label})")
        conn.close()


def snapshot_client_loop(conn, addr, state):
    label = state["label"]
    lock = state["lock"]
    print(f"[NET] Snapshot client connected: {addr} ({label})")
    try:
        request = conn.recv(1024)
        request = request.strip()

        if request.startswith(b'SAVE'):
            requested_ts = None
            if len(request) >= 4 + 8:
                requested_ts = struct.unpack('>Q', request[4:12])[0]
            with lock:
                if not state["raw_history"]:
                    conn.sendall(struct.pack('>?', False))
                    return
                if requested_ts is None:
                    ts_ns, data = state["raw_history"][-1]
                else:
                    ts_ns, data = min(state["raw_history"], key=lambda item: abs(item[0] - requested_ts))
            if data is not None:
                height, width = data.shape
                os.makedirs("./images/png", exist_ok=True)
                png_filename = f"./images/png/snapshot_{ts_ns}_{label}_{width}x{height}_gray.png"
                cv2.imwrite(png_filename, data)
                print(f"[{label.upper()}] Saved PNG snapshot {png_filename}")
                conn.sendall(struct.pack('>?', True))
            else:
                conn.sendall(struct.pack('>?', False))

        elif request.startswith(b'RECORD'):
            with lock:
                if not state["raw_history"]:
                    conn.sendall(struct.pack('>?', False))
                    return
                # history_copy = list(state["raw_history"])
                # state["raw_history"].clear()
                
                # start_ts = history_copy[0][0]
                # end_ts = history_copy[-1][0]
                start_ts = state["raw_history"][0][0]
                end_ts = state["raw_history"][-1][0]

                save_dir = f"./recordings/record_{start_ts}_{end_ts}_{label}"
                os.makedirs(save_dir, exist_ok=True)
                count = 0
                for count, (ts_ns, data) in enumerate(state["raw_history"]):
                    if data is None:
                        continue
                    height, width = data.shape
                    frame = data.copy()
                    ts_ms = ts_ns // 1_000_000
                    rel_ms = (ts_ns - start_ts) // 1_000_000
                    text_lines = [
                        f"ts_ms={ts_ms}",
                        f"rel={rel_ms}ms  f={count:03d}",
                    ]
                    font = cv2.FONT_HERSHEY_SIMPLEX
                    scale = max(width / 1280.0, 1.0)
                    thickness = max(int(scale * 2), 2)
                    line_h = int(scale * 40)
                    y = line_h
                    for line in text_lines:
                        cv2.putText(frame, line, (9, y + 2), font, scale, 0, thickness + 2, cv2.LINE_AA)
                        cv2.putText(frame, line, (9, y),     font, scale, 255, thickness, cv2.LINE_AA)
                        y += line_h
                    png_filename = f"{save_dir}/snapshot_{count:03d}_{ts_ns}_{label}_{width}x{height}_gray.png"
                    ok = cv2.imwrite(png_filename, frame)
                    if not ok:
                        conn.sendall(struct.pack('>?', False))
                        return
                conn.sendall(struct.pack('>?', True))
            print(f"[{label.upper()}] Recorded {count + 1} frames to {save_dir}")

        else:
            print(f"[NET] Unknown snapshot request: {request}")
            conn.sendall(struct.pack('>?', False))

    except OSError:
        pass
    finally:
        print(f"[NET] Snapshot client disconnected: {addr} ({label})")
        conn.close()


def serve_preview(state, port):
    label = state["label"]
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('0.0.0.0', port))
    srv.listen(8)
    srv.settimeout(1.0)
    print(f"[NET] Preview server ({label}) listening on port {port}")
    try:
        while True:
            try:
                conn, addr = srv.accept()
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                threading.Thread(target=preview_client_loop, args=(conn, addr, state), daemon=True).start()
            except socket.timeout:
                pass
    except KeyboardInterrupt:
        print("Stopped.")
    finally:
        srv.close()


def serve_snapshot(state, port):
    label = state["label"]
    snap_srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    snap_srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    snap_srv.bind(('0.0.0.0', port))
    snap_srv.listen(8)
    snap_srv.settimeout(1.0)
    print(f"[NET] Snapshot server ({label}) listening on port {port}")
    try:
        while True:
            try:
                conn, addr = snap_srv.accept()
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                threading.Thread(target=snapshot_client_loop, args=(conn, addr, state), daemon=True).start()
            except socket.timeout:
                pass
    except KeyboardInterrupt:
        print("Stopped.")
    finally:
        snap_srv.close()

# checks the camera sensor temperatures every 10 seconds and logs them to a CSV file in the temps directory
# commands in read_temp.py
def check_temp():
    os.makedirs("./temps", exist_ok=True)
    temps_filename = f"./temps/temps_{int(time.time())}.csv"

    # format for the csv
    with open(temps_filename, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["timestamp(jetson time)", "bus9_hex", "bus10_hex", "bus9_raw", "bus10_raw", "bus9_temp_c", "bus10_temp_c"])

    while True:
        read_temp_path = os.path.join(CAM_DIR, "read_temp.py")
        result = subprocess.run([sys.executable, read_temp_path], capture_output=True, text=True)
        output = result.stdout.strip()

        if output:
            print(f"[TEMP] {output}")
            try:
                data = json.loads(output)
            except json.JSONDecodeError:
                data = {}
        else:
            data = {}

        bus9 = {"reg": "", "raw": "", "temp": ""}
        bus10 = {"reg": "", "raw": "", "temp": ""}

        if isinstance(data, dict):
            b9 = data.get("9", {})
            b10 = data.get("10", {})
            bus9 = {
                "reg": b9.get("register", ""),
                "raw": b9.get("raw", ""),
                "temp": b9.get("temp_c", ""),
            }
            bus10 = {
                "reg": b10.get("register", ""),
                "raw": b10.get("raw", ""),
                "temp": b10.get("temp_c", ""),
            }

        with open(temps_filename, "a", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                datetime.now().strftime("%H:%M:%S"),
                bus9["reg"],
                bus10["reg"],
                bus9["raw"],
                bus10["raw"],
                bus9["temp"],
                bus10["temp"],
            ])

        print(f"[TEMP] Logged temperatures to {temps_filename}")
        time.sleep(10)


# ------------------------- Motor server -------------------------

def _load_gait_zero_pwm(csv_path):
    with open(csv_path, "r", newline="") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            try:
                percent = float(row["Percent_para"])
            except (ValueError, KeyError):
                continue

            if abs(percent) > 1e-6:
                continue

            try:
                pwm_t1 = int(math.floor(float(row["PWM_t1"])))
                pwm_t2 = int(math.ceil(float(row["PWM_t2"])))
            except (ValueError, KeyError):
                return None

            return pwm_t1, pwm_t2

    return None


def _load_gait_rows(csv_path):
    rows = []
    with open(csv_path, "r", newline="") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            try:
                percent = float(row["Percent_para"])
                pwm_t1 = int(math.floor(float(row["PWM_t1"])))
                pwm_t2 = int(math.ceil(float(row["PWM_t2"])))
            except (ValueError, KeyError):
                continue

            rows.append((percent, pwm_t1, pwm_t2))
            
    rows.sort(key=lambda item: item[0])
    return rows


def _interp_pwm(rows, percent):
    if not rows:
        return None

    percents = [row[0] for row in rows]
    pwm_t1 = [row[1] for row in rows]
    pwm_t2 = [row[2] for row in rows]

    if len(rows) == 1:
        return int(round(pwm_t1[0])), int(round(pwm_t2[0]))

    percent = percent % 100.0

    extended_percents = percents + [percents[0] + 100.0]
    extended_t1 = pwm_t1 + [pwm_t1[0]]
    extended_t2 = pwm_t2 + [pwm_t2[0]]

    if percent < percents[0]:
        percent += 100.0

    for i in range(len(extended_percents) - 1):
        p0 = extended_percents[i]
        p1 = extended_percents[i + 1]

        if p0 <= percent <= p1:
            if p1 == p0:
                return int(round(extended_t1[i])), int(round(extended_t2[i]))

            t = (percent - p0) / (p1 - p0)
            t1 = extended_t1[i] + t * (extended_t1[i + 1] - extended_t1[i])
            t2 = extended_t2[i] + t * (extended_t2[i + 1] - extended_t2[i])
            return int(round(t1)), int(round(t2))

    return int(round(pwm_t1[-1])), int(round(pwm_t2[-1]))

def load_all_gaits():
    base_dir = os.path.dirname(__file__)
    gaits = {}

    for leg, filename in GAIT_FILES.items():
        csv_path = os.path.join(base_dir, filename)

        if not os.path.exists(csv_path):
            raise FileNotFoundError(f"Missing gait CSV for {leg}: {csv_path}")

        rows = _load_gait_rows(csv_path)

        if len(rows) < 2:
            raise ValueError(f"Not enough valid rows in {csv_path}")

        rows = rows[::max(STRIDE, 1)]

        if len(rows) < 2:
            raise ValueError(f"Not enough rows after stride for {leg}")

        gaits[leg] = rows

    return gaits


def _send_positions_on_serial(ser, servo_positions, duration_ms):
    packet = read_cervo_pos.build_move_packet(servo_positions, duration_ms)
    ser.write(packet)
    ser.flush()


def _open_serial():
    if not _serial_available:
        return None
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD, timeout=0.1)
        print(f"[MOTOR] Serial connected on {SERIAL_PORT}")
        return ser
    except Exception:
        print("[MOTOR] WARNING: Serial not found. Running in dummy mode.")
        return None


def _run_walk_sequence(serial_state, cmd, gaits):
    global WALK_THREAD
    import fourleg_walk
    
    def _worker():
        WALKING.set()
        with SERIAL_LOCK:
            ser = serial_state.get("ser")
            if ser:
                try:
                    ser.close()
                except Exception:
                    pass
                serial_state["ser"] = None
        try:
            print("[MOTOR] Starting walk sequence...")
            fourleg_walk.run_walk(stop_event=WALK_STOP, gaits=gaits)
            print("[MOTOR] Walk sequence finished.")
        finally:
            with SERIAL_LOCK:
                serial_state["ser"] = _open_serial()
            WALKING.clear()
    if cmd == b"w":
        if WALKING.is_set():
            print("[MOTOR] Walk already running.")
            return
        WALK_STOP.clear()
        # otherwise start the walk sequence in another thread
        threading.Thread(target=_worker, daemon=True).start()
        
    elif cmd == b"a" or cmd == b"d":
        print("STOP WALK")
        WALK_STOP.set()


def _run_twerk_sequence(serial_state, gaits):
    global TWERK_THREAD
    if TWERKING.is_set():
        print("[MOTOR] Twerk already running.")
        return

    if WALKING.is_set():
        print("[MOTOR] Cannot twerk while walking.")
        return

    def _worker():
        WALKING.set()
        TWERKING.set()
        TWERK_STOP.clear()

        with SERIAL_LOCK:
            ser = serial_state.get("ser")
            if not ser:
                serial_state["ser"] = _open_serial()
                ser = serial_state.get("ser")

        if not ser:
            print("[MOTOR] Twerk aborted: serial not available.")
            TWERKING.clear()
            WALKING.clear()
            return

        back_legs = ["back_left", "back_right"]
        front_legs = ["front_left", "front_right"]

        def _build_positions(back_percent):
            positions = []

            for leg in back_legs:
                rows = gaits.get(leg)
                pwm_pair = _interp_pwm(rows, back_percent)
                if not pwm_pair:
                    continue
                pwm_t1, pwm_t2 = pwm_pair
                servo_ids = LEG_SERVO_IDS[leg]
                positions.append((servo_ids["theta1"], pwm_t1))
                positions.append((servo_ids["theta2"], pwm_t2))

            for leg in front_legs:
                rows = gaits.get(leg)
                pwm_pair = _interp_pwm(rows, TWERK_FRONT_PERCENT)
                if not pwm_pair:
                    continue
                pwm_t1, pwm_t2 = pwm_pair
                servo_ids = LEG_SERVO_IDS[leg]
                positions.append((servo_ids["theta1"], pwm_t1))
                positions.append((servo_ids["theta2"], pwm_t2))

            return positions

        print("[MOTOR] Starting twerk sequence...")
        try:
            back_percent = TWERK_DOWN_PERCENT
            while not TWERK_STOP.is_set():
                positions = _build_positions(back_percent)
                if positions:
                    _send_positions_on_serial(ser, positions, TWERK_STEP_MS)

                if TWERK_STOP.wait(TWERK_STEP_MS / 1000.0):
                    break

                back_percent = (
                    TWERK_UP_PERCENT
                    if back_percent == TWERK_DOWN_PERCENT
                    else TWERK_DOWN_PERCENT
                )
        finally:
            print("[MOTOR] Twerk sequence finished.")
            TWERKING.clear()
            WALKING.clear()

    TWERK_THREAD = threading.Thread(target=_worker, daemon=True)
    TWERK_THREAD.start()
            
    
        
        
        
        
        


# ------------------------- IMU Logger -------------------------
def _imu_stderr_reader(process):
    for line in process.stderr:
        line = line.decode(errors="replace").rstrip()
        if line:
            print(f"[IMU] {line}")


def _imu_file_watcher(process, data_dir):
    """Watch IMU data dir for new files and report them, mirroring [TEMP] log style."""
    try:
        known_files = set(os.listdir(data_dir))
    except OSError:
        known_files = set()

    while process.poll() is None:
        try:
            current = set(os.listdir(data_dir))
            for f in sorted(current - known_files):
                print(f"[IMU] Logging to {os.path.join(data_dir, f)}")
            known_files = current
        except OSError:
            pass
        time.sleep(1.0)

    rc = process.poll()
    if rc:
        print(f"[IMU] Logger exited with code {rc}")


def _start_imu_logger():
    global IMU_LOGGER_PROCESS
    with IMU_LOGGER_LOCK:
        if IMU_LOGGER_PROCESS and IMU_LOGGER_PROCESS.poll() is None:
            return IMU_LOGGER_PROCESS

        os.makedirs(IMU_DATA_DIR, exist_ok=True)

        if not os.path.exists(IMU_LOGGER_BIN):
            if not os.path.exists(IMU_LOGGER_SRC):
                print(f"[IMU] Missing IMU logger source: {IMU_LOGGER_SRC}")
                return None
            result = subprocess.run(
                ["gcc", "-O2", "-o", IMU_LOGGER_BIN, IMU_LOGGER_SRC],
                capture_output=True,
                text=True,
            )
            if result.returncode != 0:
                print(f"[IMU] Build failed: {result.stderr.strip()}")
                return None

        env = os.environ.copy()
        env["IMU_LOG_DIR"] = IMU_DATA_DIR
        IMU_LOGGER_PROCESS = subprocess.Popen(
            [IMU_LOGGER_BIN],
            cwd=IMU_DIR,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
            env=env,
        )
        print(f"[IMU] Logger started, output dir: {IMU_DATA_DIR}")

        threading.Thread(target=_imu_stderr_reader, args=(IMU_LOGGER_PROCESS,), daemon=True).start()
        threading.Thread(target=_imu_file_watcher, args=(IMU_LOGGER_PROCESS, IMU_DATA_DIR), daemon=True).start()

        return IMU_LOGGER_PROCESS


def _stop_imu_logger():
    global IMU_LOGGER_PROCESS
    with IMU_LOGGER_LOCK:
        if not IMU_LOGGER_PROCESS or IMU_LOGGER_PROCESS.poll() is not None:
            IMU_LOGGER_PROCESS = None
            return
        IMU_LOGGER_PROCESS.terminate()
        IMU_LOGGER_PROCESS = None
        print("[IMU] Logger stopped")
        
# ---------------------------------------------------------


# client loop for motor controls
# w for walk q for quit but q maybe doesnt work rn. just ctrl c in terminal
def _command_client_loop(conn, addr, serial_state):
    print(f"[CMD] Client connected: {addr}")
    try:
        global GAITS
        GAITS = load_all_gaits()
        if not GAITS:
            print("[CMD] No valid gait data loaded. Commands will not work.")
            return
        
        while True:
            data = conn.recv(1024)
            if not data:
                break

            cmd = data.strip()[:1].lower()
            if cmd == b"t":
                if TWERKING.is_set():
                    TWERK_STOP.set()
                else:
                    _run_twerk_sequence(serial_state, gaits=GAITS)
                conn.sendall(b"OK\n")
            # START WALK or TURN
            elif cmd == b"w" or cmd == b"a" or cmd == b"d":
                if TWERKING.is_set():
                    TWERK_STOP.set()
                _start_imu_logger()
                _run_walk_sequence(serial_state, cmd, gaits=GAITS)
                conn.sendall(b"OK\n")
            # END WALK
            elif cmd == b"q":
                if TWERKING.is_set():
                    TWERK_STOP.set()
                _stop_imu_logger()
                SHUTDOWN.set()
                conn.sendall(b"OK\n")
                break
            else:
                conn.sendall(b"UNKNOWN\n")
    except OSError:
        pass
    finally:
        print(f"[CMD] Client disconnected: {addr}")
        conn.close()

# serves incoming motor control commands and walk start/stop commands
def _serve_commands(serial_state):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('0.0.0.0', COMMAND_PORT))
    srv.listen(4)
    srv.settimeout(1.0)
    print(f"[CMD] Listening on port {COMMAND_PORT}")

    try:
        while not SHUTDOWN.is_set():
            try:
                conn, addr = srv.accept()
                threading.Thread(
                    target=_command_client_loop,
                    args=(conn, addr, serial_state),
                    daemon=True,
                ).start()
            except socket.timeout:
                pass
    except KeyboardInterrupt:
        print("Stopped.")
    finally:
        srv.close()

# # calibrates the servos to the zero positions in the gait cycle
# def calibrate_servos(port=SERIAL_PORT, baud=BAUD, duration_ms=500, tolerance=3, only_ids=None):
#     ordered_ids = [sid for _, (sid, _, _) in sorted(_SERVO_MAP.items())]
#     if only_ids:
#         only_ids_set = set(only_ids)
#         ordered_ids = [sid for sid in ordered_ids if sid in only_ids_set]

#     positions = read_cervo_pos.read_positions(port, baud, ordered_ids, verbose=False)
#     if not positions:
#         print("Failed to read servo positions for calibration.")
#         return None

#     target_pwm = {}
#     for leg_name, filename in GAIT_FILES.items():
#         csv_path = os.path.join(GAIT_BASE_DIR, filename)
#         if not os.path.exists(csv_path):
#             print(f"Missing gait CSV: {csv_path}")
#             continue

#         zero_pwm = _load_gait_zero_pwm(csv_path)
#         if not zero_pwm:
#             print(f"Could not read gait zero PWM from: {csv_path}")
#             continue

#         t1_pwm, t2_pwm = zero_pwm
#         target_pwm[LEG_SERVO_IDS[leg_name]["theta1"]] = t1_pwm
#         target_pwm[LEG_SERVO_IDS[leg_name]["theta2"]] = t2_pwm

#     moves = []
#     for idx in sorted(_SERVO_MAP.keys()):
#         servo_id = _SERVO_MAP[idx][0]
#         if ordered_ids and servo_id not in ordered_ids:
#             continue
#         if servo_id not in target_pwm:
#             continue

#         current = positions.get(servo_id)
#         if current is None:
#             print(f"No position for servo {servo_id}")
#             continue

#         desired = target_pwm[servo_id]
#         if abs(current - desired) <= tolerance:
#             continue

#         moves.append((servo_id, desired))

#     if not moves:
#         print("Calibration: all target servos already at gait 0.")
#         return []

#     read_cervo_pos.send_positions(port, baud, moves, duration_ms, verbose=True)
#     return moves


# # CALIB = _build_calib()

def build_hiwonder_packet(angles, dt):
    active_servos = []
    for idx, (phys_id, sim_min, sim_max, hw_min, hw_max) in CALIB.items():
        raw_pwm = np.interp(angles[idx], [sim_min, sim_max], [hw_min, hw_max])
        pwm = int(np.clip(raw_pwm, 0, 1000))
        active_servos.append((phys_id, pwm))

    if not active_servos:
        return None

    num_servos = len(active_servos)
    duration = int(dt * 1000)

    buf = bytearray(b'\x55\x55')
    buf.append((num_servos * 3) + 5)
    buf.append(0x03)
    buf.append(num_servos)
    buf.extend(duration.to_bytes(2, 'little'))

    for s_id, pos in active_servos:
        buf.append(s_id)
        buf.extend(pos.to_bytes(2, 'little'))

    return buf


def client_loop(conn, addr, serial_state):
    print(f"[MOTOR] Client connected: {addr}")
    dt = 1.0 / HZ
    buf = b''
    _tick = 0
    try:
        while True:
            conn.setblocking(True)
            while len(buf) < 48:
                chunk = conn.recv(4096)
                if not chunk:
                    raise ConnectionError("client disconnected")
                buf += chunk

            conn.setblocking(False)
            try:
                while True:
                    chunk = conn.recv(65536)
                    if not chunk:
                        raise ConnectionError("client disconnected")
                    buf += chunk
            except BlockingIOError:
                pass

            n = len(buf) // 48
            if n > 1:
                buf = buf[(n - 1) * 48:]

            data, buf = buf[:48], buf[48:]
            angles = struct.unpack('>12f', data)
            packet = build_hiwonder_packet(angles, dt)
            if packet and not WALKING.is_set():
                with SERIAL_LOCK:
                    ser = serial_state.get("ser")
                    if ser:
                        ser.write(packet)
            _tick += 1
            if _tick % 40 == 0:
                print(f"[DBG] FL {angles[0]:.0f}/{angles[1]:.0f}/{angles[2]:.0f} "
                      f"FR {angles[3]:.0f}/{angles[4]:.0f}/{angles[5]:.0f} "
                      f"BL {angles[6]:.0f}/{angles[7]:.0f}/{angles[8]:.0f} "
                      f"BR {angles[9]:.0f}/{angles[10]:.0f}/{angles[11]:.0f}")
    except Exception as e:
        print(f"[MOTOR] Client disconnected: {e}")
    finally:
        conn.close()


def motor_main():
    if not _serial_available:
        print("[MOTOR] WARNING: pyserial not installed. Running in dummy mode.")

    serial_state = {"ser": _open_serial()}

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('0.0.0.0', MOTOR_PORT))
    srv.listen(1)
    srv.settimeout(1.0)
    print(f"[MOTOR] Listening on port {MOTOR_PORT}")

    
    threading.Thread(target=_serve_commands, args=(serial_state,), daemon=True).start()

    try:
        while not SHUTDOWN.is_set():
            try:
                conn, addr = srv.accept()
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                threading.Thread(target=client_loop, args=(conn, addr, serial_state), daemon=True).start()
            except socket.timeout:
                pass
    except KeyboardInterrupt:
        print("Stopped.")
    finally:
        srv.close()
        with SERIAL_LOCK:
            ser = serial_state.get("ser")
            if ser:
                ser.close()

def calculate_depth():
    import stereo_depth as sd
    while True:
        time.sleep(1)
        print("Calculating depth...")
        # get the latest frames from the cameras
        frame0 = _cam_state[0]["frame"]
        frame1 = _cam_state[1]["frame"]
        # calculate the depth
        depth, depth_vis = sd.run_live(frame0, frame1)
        print(f"Depth: {depth}")

        # check if the depth of any object is greater than 1000mm
        closest = np.min(depth)

        # if the closest object is closer than 1000mm, stop the walk
        if closest < 1000:
            print("Stopping walk")
            WALK_STOP.set()
        else:
            if WALKING.is_set():
                print("Continuing walk")
                WALK_STOP.clear()

def main():
    # start the capture loop for cam0 and cam1 
    for state in _cam_state.values():
        threading.Thread(target=capture_loop, args=(state,), daemon=True).start()
    
    # start serving the preview and snapshot servers for cam0 and cam1
    threading.Thread(target=serve_preview, args=(_cam_state[0], CAMERA_PORT_0), daemon=True).start()
    threading.Thread(target=serve_preview, args=(_cam_state[1], CAMERA_PORT_1), daemon=True).start()
    threading.Thread(target=serve_snapshot, args=(_cam_state[0], SNAPSHOT_PORT_0), daemon=True).start()
    threading.Thread(target=serve_snapshot, args=(_cam_state[1], SNAPSHOT_PORT_1), daemon=True).start()
    
    # start the sensor temperature logger and motor command server
    threading.Thread(target=check_temp, daemon=True).start()
    threading.Thread(target=motor_main, daemon=True).start()

    # start calculating depth
    threading.Thread(target=calculate_depth, daemon=True).start()

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("Stopped main.")
    finally:
        SHUTDOWN.set()
        for state in _cam_state.values():
            state["cap"].release()
        _stop_imu_logger()

if __name__ == '__main__':
    main()
