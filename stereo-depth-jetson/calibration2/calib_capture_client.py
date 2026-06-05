import argparse
import socket
import struct
import threading
import time

import cv2
import numpy as np
import yaml

DEFAULT_HOST = "100.107.122.126"
CAMERA_PORT_0 = 9999
CAMERA_PORT_1 = 9994
CAPTURE_PORT_0 = 9998
CAPTURE_PORT_1 = 9993


def load_settings(path):
    with open(path, "r") as f:
        data = yaml.safe_load(f)
    for key in (
        "mono_calibration_frames",
        "stereo_calibration_frames",
        "cooldown",
        "view_resize",
    ):
        if key not in data:
            raise ValueError(f"Missing '{key}' in settings file")
    return data


class CameraReceiver:
    def __init__(self, host, port):
        self._host = host
        self._port = port
        self._lock = threading.Lock()
        self._frame = None
        self._frame_ts_ns = None
        self.connected = False
        threading.Thread(target=self._recv_loop, daemon=True).start()

    def read(self):
        with self._lock:
            return None if self._frame is None else self._frame.copy()

    def read_timestamp(self):
        with self._lock:
            return self._frame_ts_ns

    def _recv_loop(self):
        while True:
            sock = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(5.0)
                sock.connect((self._host, self._port))
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.connected = True
                buf = b""
                while True:
                    while len(buf) < 4:
                        chunk = sock.recv(4096)
                        if not chunk:
                            raise ConnectionError("server closed")
                        buf += chunk
                    length = struct.unpack(">I", buf[:4])[0]
                    buf = buf[4:]
                    while len(buf) < length:
                        chunk = sock.recv(65536)
                        if not chunk:
                            raise ConnectionError("server closed")
                        buf += chunk
                    jpg, buf = buf[:length], buf[length:]
                    ts_ns = None
                    if len(jpg) >= 8:
                        ts_ns = struct.unpack(">Q", jpg[:8])[0]
                        jpg = jpg[8:]
                    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE)
                    if img is not None:
                        with self._lock:
                            self._frame = img
                            self._frame_ts_ns = ts_ns
            except Exception:
                self.connected = False
                with self._lock:
                    self._frame = None
                time.sleep(2.0)
            finally:
                if sock:
                    try:
                        sock.close()
                    except Exception:
                        pass


def send_capture(host, port, cmd, ts_ns=None, frame_id=None):
    sock = None
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(10.0)
        sock.connect((host, port))
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        payload = cmd
        if ts_ns is not None:
            payload += struct.pack(">Q", ts_ns)
        if frame_id is not None:
            payload += struct.pack(">I", frame_id)
        sock.sendall(payload)
        rsp = sock.recv(1)
        if not rsp:
            return False
        return struct.unpack(">?", rsp)[0]
    except Exception:
        return False
    finally:
        if sock:
            try:
                sock.close()
            except Exception:
                pass


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("settings", help="Path to calibration_settings.yaml")
    parser.add_argument("--host", default=DEFAULT_HOST, help="Jetson IP/hostname")
    args = parser.parse_args()

    settings = load_settings(args.settings)
    mono_target = int(settings["mono_calibration_frames"])
    stereo_target = int(settings["stereo_calibration_frames"])
    cooldown_frames = int(settings["cooldown"])

    cam0 = CameraReceiver(args.host, CAMERA_PORT_0)
    cam1 = CameraReceiver(args.host, CAMERA_PORT_1)

    steps = [
        {"name": "mono_cam0", "target": mono_target, "cam": 0},
        {"name": "mono_cam1", "target": mono_target, "cam": 1},
        {"name": "stereo_pair", "target": stereo_target, "cam": None},
    ]

    step_idx = 0
    capturing = False
    saved = 0
    cooldown = cooldown_frames

    window = "Calibration Capture"
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)

    while True:
        f0 = cam0.read()
        f1 = cam1.read()

        if f0 is None:
            f0 = np.zeros((240, 320), dtype=np.uint8)
        if f1 is None:
            f1 = np.zeros((240, 320), dtype=np.uint8)

        d0 = cv2.resize(f0, (320, 240))
        d1 = cv2.resize(f1, (320, 240))

        display = np.hstack([d0, d1])

        if step_idx < len(steps):
            step = steps[step_idx]
            label = step["name"].replace("_", " ")
            msg = f"Step {step_idx + 1}/{len(steps)}: {label}"
            cv2.putText(display, msg, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, 255, 1)
            if capturing:
                cv2.putText(
                    display,
                    f"Cooldown: {cooldown}  Saved: {saved}/{step['target']}",
                    (10, 45),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    255,
                    1,
                )
            else:
                cv2.putText(
                    display,
                    "Press SPACE to start, N to skip step",
                    (10, 45),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    255,
                    1,
                )
        else:
            cv2.putText(display, "All steps complete", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, 255, 1)

        cv2.imshow(window, display)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break

        if step_idx >= len(steps):
            continue

        if key == ord(" ") and not capturing:
            capturing = True
            saved = 0
            cooldown = cooldown_frames

        if key == ord("n"):
            capturing = False
            saved = 0
            cooldown = cooldown_frames
            step_idx += 1
            continue

        if not capturing:
            continue

        cooldown -= 1
        if cooldown > 0:
            continue

        step = steps[step_idx]
        if step["cam"] == 0:
            ts = cam0.read_timestamp()
            ok = send_capture(args.host, CAPTURE_PORT_0, b"SAVE", ts_ns=ts, frame_id=saved)
        elif step["cam"] == 1:
            ts = cam1.read_timestamp()
            ok = send_capture(args.host, CAPTURE_PORT_1, b"SAVE", ts_ns=ts, frame_id=saved)
        else:
            ts0 = cam0.read_timestamp()
            ts1 = cam1.read_timestamp()
            pair_ts = ts0 if ts0 is not None else ts1
            ok0 = send_capture(args.host, CAPTURE_PORT_0, b"PAIR", ts_ns=pair_ts, frame_id=saved)
            ok1 = send_capture(args.host, CAPTURE_PORT_1, b"PAIR", ts_ns=pair_ts, frame_id=saved)
            ok = ok0 and ok1

        if ok:
            saved += 1
        else:
            print("Capture failed; retrying")

        cooldown = cooldown_frames

        if saved >= step["target"]:
            capturing = False
            saved = 0
            cooldown = cooldown_frames
            step_idx += 1

    cv2.destroyAllWindows()
