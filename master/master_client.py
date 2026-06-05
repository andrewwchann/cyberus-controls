import socket
import struct
import threading
import time
import numpy as np
import os
import cv2

JETSON_IP = '100.107.122.126'
CAMERA_PORT_0 = 9999
CAMERA_PORT_1 = 9994
CAPTURE_PORT_0 = 9998
CAPTURE_PORT_1 = 9993
MOTOR_COMMAND_PORT = 9997


class CameraReceiver:
    def __init__(self, host=JETSON_IP, port=CAMERA_PORT_0, capture_port=CAPTURE_PORT_0):
        self._host = host
        self._port = port
        self._capture_port = capture_port
        self._connected_capture = False
        self._lock = threading.Lock()
        self._frame = None
        self._frame_ts_ns = None
        self.connected = False
        threading.Thread(target=self._recv_loop, daemon=True).start()

    def read(self):
        with self._lock:
            return self._frame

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
                print(f"[CAM] Connected to Jetson at {self._host}:{self._port}")
                buf = b''
                while True:
                    while len(buf) < 4:
                        chunk = sock.recv(4096)
                        if not chunk:
                            raise ConnectionError("server closed")
                        buf += chunk
                    length = struct.unpack('>I', buf[:4])[0]
                    buf = buf[4:]
                    while len(buf) < length:
                        chunk = sock.recv(65536)
                        if not chunk:
                            raise ConnectionError("server closed")
                        buf += chunk
                        
                    jpg, buf = buf[:length], buf[length:]
                    ts_ns = None
                    if len(jpg) >= 8:
                        ts_ns = struct.unpack('>Q', jpg[:8])[0]
                        jpg = jpg[8:]
                    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE)
                    if img is not None:
                        with self._lock:
                            self._frame = img.copy()
                            self._frame_ts_ns = ts_ns
                        
                            
            except Exception as e:
                self.connected = False
                with self._lock:
                    self._frame = None
                print(f"[CAM] Disconnected ({e}) — retrying in 3s…")
                time.sleep(3.0)
            finally:
                if sock:
                    try:
                        sock.close()
                    except Exception:
                        pass
    
    def read_exact(self, sock, length):
        buf = b''
        while len(buf) < length:
            chunk = sock.recv(length - len(buf))
            if not chunk:
                raise ConnectionError("server closed")
            buf += chunk
        return buf

    def save_raw_snapshot(self, frame_id=0, cmd=None, save_dir="./images"):
        sock = None
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(10.0)
            sock.connect((self._host, self._capture_port))
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._connected_capture = True
            
            if cmd == ord('s'):
                # send SAVE request to camera server on the jetson
                ts_ns = self.read_timestamp()
                if ts_ns is None:
                    sock.sendall(b"SAVE")
                else:
                    # send SAVE command followed by timestamp for naming and matching
                    sock.sendall(b"SAVE" + struct.pack('>Q', ts_ns))
                
                rsp = self.read_exact(sock, 1)
                success = struct.unpack('>?', rsp)[0]
                if not success:
                    print("[CAM] Snapshot request failed on server")
                    return False
                print("[CAM] Snapshot request succeeded on server")
                return True
                
            elif cmd == ord('r'):
                # send RECORD to the server, which will trigger it to save the prev N amount of frames
                # it will save them to the jetson where they can be converted to a clip and analyzed
                sock.sendall(b"RECORD")
                rsp = self.read_exact(sock, 1)
                success = struct.unpack('>?', rsp)[0]
                if not success:
                    print("[CAM] Record request failed on server")
                    return False
                print("[CAM] Record request succeeded on server")
                return True
        except Exception as e:
            print(f"[CAM] Failed to save snapshot: {e}")
            return False
        
        finally:
            if sock:
                try:
                    sock.close()
                except Exception:
                    pass


class MotorCommandClient:
    def __init__(self, host=JETSON_IP, port=MOTOR_COMMAND_PORT):
        self._host = host
        self._port = port

    def _send(self, payload):
        sock = None
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(5.0)
            sock.connect((self._host, self._port))
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.sendall(payload)
            rsp = sock.recv(64)
            return rsp.decode(errors="ignore").strip()
        except Exception as e:
            print(f"[MOTOR] Command failed: {e}")
            return None
        finally:
            if sock:
                try:
                    sock.close()
                except Exception:
                    pass

    def start_walk(self):
        return self._send(b"w")

    def shutdown_server(self):
        return self._send(b"q")
    



def main():
    cam0 = CameraReceiver(host=JETSON_IP, port=CAMERA_PORT_0, capture_port=CAPTURE_PORT_0)
    cam1 = CameraReceiver(host=JETSON_IP, port=CAMERA_PORT_1, capture_port=CAPTURE_PORT_1)
    motor = MotorCommandClient()
    window = "Jetson Stereo Camera"
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    frame_id = 0
    H, W = 240, 320

    while True:
        f0 = cam0.read()
        f1 = cam1.read()

        d0 = cv2.resize(f0, (W, H)) if f0 is not None else np.zeros((H, W), dtype=np.uint8)
        d1 = cv2.resize(f1, (W, H)) if f1 is not None else np.zeros((H, W), dtype=np.uint8)

        cv2.putText(d0, "CAM0", (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, 255, 1)
        cv2.putText(d1, "CAM1", (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, 255, 1)

        display = np.hstack([d0, d1])
        cv2.imshow(window, display)

        key = cv2.waitKey(1) & 0xFF

        if key == ord('s'):
            if f0 is not None:
                cam0.save_raw_snapshot(frame_id=frame_id, cmd=key)
            if f1 is not None:
                cam1.save_raw_snapshot(frame_id=frame_id, cmd=key)
            frame_id += 1
        if key == ord('r'):
            t0 = threading.Thread(target=cam0.save_raw_snapshot, kwargs={"frame_id": frame_id, "cmd": key}, daemon=True)
            t1 = threading.Thread(target=cam1.save_raw_snapshot, kwargs={"frame_id": frame_id, "cmd": key}, daemon=True)
            t0.start(); t1.start()
            t0.join(); t1.join()
        
        # --- WALKING ---
        if key == ord('w'):
            rsp = motor.start_walk()
            if rsp:
                print(f"[MOTOR] Walk command response: {rsp}")
        if key == ord('a'):
            rsp = motor._send(b"a")
            if rsp:
                print(f"[MOTOR] Left turn command response: {rsp}")
        if key == ord('d'):
            rsp = motor._send(b"d")
            if rsp:
                print(f"[MOTOR] Right turn command response: {rsp}")
        if key == ord('t'):
            rsp = motor._send(b"t")
            if rsp:
                print(f"[MOTOR] TWERK: {rsp}")
        # ----------------
        if key == ord('x'):
            rsp = motor.shutdown_server()
            if rsp:
                print(f"[MOTOR] Shutdown command response: {rsp}")
        if key in (ord('q'), 27):
            motor.shutdown_server()
            break

    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
