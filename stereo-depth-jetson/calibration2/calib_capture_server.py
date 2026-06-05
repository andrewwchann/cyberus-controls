import os
import socket
import struct
import sys
import threading
import time
from collections import deque

import cv2 as cv
import yaml

PREVIEW_PORTS = {0: 9999, 1: 9994}
SNAPSHOT_PORTS = {0: 9998, 1: 9993}
JPEG_QUALITY = 130
HISTORY_LEN = 150


def gst_pipeline(sensor_id, width, height, fps=30):
    return (
        f"nvarguscamerasrc sensor-id={sensor_id} ! "
        f"video/x-raw(memory:NVMM),width={width},height={height},framerate={fps}/1 ! "
        "nvvidconv ! video/x-raw,format=GRAY8 ! appsink drop=1"
    )


def load_settings(path):
    if not os.path.exists(path):
        raise FileNotFoundError(f"Settings file not found: {path}")
    with open(path, "r") as f:
        data = yaml.safe_load(f)
    for key in ("camera0", "camera1", "frame_width", "frame_height"):
        if key not in data:
            raise ValueError(f"Missing '{key}' in settings file")
    return data


def capture_loop(state):
    cap = state["cap"]
    lock = state["lock"]
    encode_params = [cv.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]
    fail_count = 0
    while True:
        ret, img = cap.read()
        if ret:
            fail_count = 0
            ts_ns = time.time_ns()
            preview = cv.resize(img, state["preview_size"])
            ok, buf = cv.imencode(".jpg", preview, encode_params)
            if ok:
                with lock:
                    state["preview_frame"] = buf.tobytes()
                    state["preview_ts_ns"] = ts_ns
                    state["raw_history"].append((ts_ns, img.copy()))
        else:
            fail_count += 1
            if fail_count == 1 or fail_count % 100 == 0:
                label = state["label"]
                print(f"[{label}] cap.read() failed (count={fail_count})")
            time.sleep(0.01)


def preview_server(state, port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("", port))
    sock.listen(5)
    label = state["label"]
    print(f"[{label}] preview server listening on port {port}")
    while True:
        conn, addr = sock.accept()
        threading.Thread(
            target=preview_client_loop, args=(conn, addr, state), daemon=True
        ).start()


def preview_client_loop(conn, addr, state):
    label = state["label"]
    lock = state["lock"]
    print(f"[{label}] preview client connected: {addr}")
    try:
        while True:
            with lock:
                data = state["preview_frame"]
                ts_ns = state["preview_ts_ns"]
            if data is None:
                time.sleep(0.01)
                continue
            if ts_ns is None:
                payload = data
            else:
                payload = struct.pack(">Q", ts_ns
                ) + data
            conn.sendall(struct.pack(">I", len(payload)) + payload)
            time.sleep(1.0 / 30)
    except OSError:
        pass
    finally:
        print(f"[{label}] preview client disconnected: {addr}")
        conn.close()


def snapshot_server(state, port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("", port))
    sock.listen(5)
    label = state["label"]
    print(f"[{label}] snapshot server listening on port {port}")
    while True:
        conn, addr = sock.accept()
        threading.Thread(
            target=snapshot_client_loop, args=(conn, addr, state), daemon=True
        ).start()


def snapshot_client_loop(conn, addr, state):
    label = state["label"]
    lock = state["lock"]
    try:
        request = conn.recv(1024)
        if not request:
            return
        cmd = request[:4]
        ts_ns = None
        frame_id = None
        if len(request) >= 12:
            ts_ns = struct.unpack(">Q", request[4:12])[0]
        if len(request) >= 16:
            frame_id = struct.unpack(">I", request[12:16])[0]

        if cmd not in (b"SAVE", b"PAIR"):
            conn.sendall(struct.pack(">?", False))
            return

        with lock:
            if not state["raw_history"]:
                conn.sendall(struct.pack(">?", False))
                return
            if ts_ns is None:
                ts_ns, data = state["raw_history"][-1]
            else:
                ts_ns, data = min(
                    state["raw_history"], key=lambda item: abs(item[0] - ts_ns)
                )

        if data is None:
            conn.sendall(struct.pack(">?", False))
            return

        if cmd == b"PAIR":
            out_dir = state["pair_dir"]
            counter_key = "pair"
        else:
            out_dir = state["frames_dir"]
            counter_key = "frames"

        os.makedirs(out_dir, exist_ok=True)
        if frame_id is None:
            frame_id = state["counters"][counter_key]
            state["counters"][counter_key] += 1

        filename = os.path.join(out_dir, f"{label}_{frame_id}.png")
        ok = cv.imwrite(filename, data)
        if ok:
            conn.sendall(struct.pack(">?", True))
            print(f"[{label}] saved {filename}")
        else:
            conn.sendall(struct.pack(">?", False))
    except OSError:
        pass
    finally:
        conn.close()


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print('Call with settings filename: "python3 calib_capture_server.py calibration_settings.yaml"')
        sys.exit(1)

    settings = load_settings(sys.argv[1])

    width = int(settings["frame_width"])
    height = int(settings["frame_height"])

    cam_ids = {
        0: int(settings["camera0"]),
        1: int(settings["camera1"]),
    }

    states = {}
    for idx in (0, 1):
        cam_name = f"camera{idx}"
        cap = cv.VideoCapture(gst_pipeline(cam_ids[idx], width, height), cv.CAP_GSTREAMER)
        if not cap.isOpened():
            print(f"[{cam_name}] WARNING: could not open camera id {cam_ids[idx]}")
        else:
            print(f"[{cam_name}] opened camera id {cam_ids[idx]}")

        states[idx] = {
            "cap": cap,
            "lock": threading.Lock(),
            "preview_frame": None,
            "preview_ts_ns": None,
            "raw_history": deque(maxlen=HISTORY_LEN),
            "label": cam_name,
            "frames_dir": "frames",
            "pair_dir": "frames_pair",
            "counters": {"frames": 0, "pair": 0},
            "preview_size": (640, 480),
        }

        threading.Thread(target=capture_loop, args=(states[idx],), daemon=True).start()
        threading.Thread(target=preview_server, args=(states[idx], PREVIEW_PORTS[idx]), daemon=True).start()
        threading.Thread(target=snapshot_server, args=(states[idx], SNAPSHOT_PORTS[idx]), daemon=True).start()

    print("Calibration capture server running. Press Ctrl+C to stop.")
    while True:
        time.sleep(1)
