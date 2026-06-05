import argparse
import os
import socket
import struct
import time

import numpy as np
import cv2

from calib import (
    calibrate_camera_for_intrinsic_parameters,
    check_calibration,
    get_cam1_to_world_transforms,
    get_world_space_origin,
    get_projection_matrix,
    parse_calibration_settings_file,
    save_camera_intrinsics,
    save_extrinsic_calibration_parameters,
    stereo_calibrate,
)


def _read_exact(sock, length):
    buf = b""
    while len(buf) < length:
        chunk = sock.recv(length - len(buf))
        if not chunk:
            raise ConnectionError("server closed")
        buf += chunk
    return buf


def _recv_preview_frame(host, port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(5.0)
    sock.connect((host, port))
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    return sock


def _draw_axes(frame, pixel_points, label):
    if frame.ndim == 2:
        frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)

    colors = [(0, 0, 255), (0, 255, 0), (255, 0, 0)]
    origin = tuple(pixel_points[0].astype(np.int32))
    for col, point in zip(colors, pixel_points[1:]):
        point = tuple(point.astype(np.int32))
        cv2.line(frame, origin, point, col, 2)
    cv2.putText(frame, label, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    return frame


def _project_axes_points(cmtx, R, T, zshift=60.0):
    coordinate_points = np.array(
        [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    )
    z_shift = np.array([0.0, 0.0, zshift]).reshape((1, 3))
    draw_axes_points = 5 * coordinate_points + z_shift

    P = get_projection_matrix(cmtx, R, T)
    pixel_points = []
    for point in draw_axes_points:
        X = np.array([point[0], point[1], point[2], 1.0])
        uv = P @ X
        uv = np.array([uv[0], uv[1]]) / uv[2]
        pixel_points.append(uv)
    return np.array(pixel_points)


def check_calibration_jetson(host, port0, port1, cmtx0, R0, T0, cmtx1, R1, T1, zshift=60.0):
    points0 = _project_axes_points(cmtx0, R0, T0, zshift=zshift)
    points1 = _project_axes_points(cmtx1, R1, T1, zshift=zshift)

    sock0 = _recv_preview_frame(host, port0)
    sock1 = _recv_preview_frame(host, port1)

    try:
        while True:
            length0 = struct.unpack(">I", _read_exact(sock0, 4))[0]
            payload0 = _read_exact(sock0, length0)
            jpg0 = payload0[8:] if len(payload0) >= 8 else payload0
            frame0 = cv2.imdecode(np.frombuffer(jpg0, np.uint8), cv2.IMREAD_GRAYSCALE)

            length1 = struct.unpack(">I", _read_exact(sock1, 4))[0]
            payload1 = _read_exact(sock1, length1)
            jpg1 = payload1[8:] if len(payload1) >= 8 else payload1
            frame1 = cv2.imdecode(np.frombuffer(jpg1, np.uint8), cv2.IMREAD_GRAYSCALE)

            if frame0 is None or frame1 is None:
                time.sleep(0.01)
                continue

            frame0 = _draw_axes(frame0, points0, "CAM0")
            frame1 = _draw_axes(frame1, points1, "CAM1")
            display = np.hstack([frame0, frame1])
            cv2.imshow("Jetson Calibration Check", display)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
    finally:
        try:
            sock0.close()
        except Exception:
            pass
        try:
            sock1.close()
        except Exception:
            pass
        cv2.destroyAllWindows()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("settings", help="Path to calibration_settings.yaml")
    parser.add_argument(
        "--world-frame-index",
        type=int,
        default=None,
        help="Optional frame index in frames_pair to define a world origin",
    )
    parser.add_argument(
        "--check-jetson",
        action="store_true",
        help="Show axis overlay from Jetson preview stream instead of local cameras",
    )
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="Jetson IP/hostname for preview stream",
    )
    parser.add_argument(
        "--skip-check",
        action="store_true",
        help="Skip live axis overlay check",
    )
    args = parser.parse_args()

    parse_calibration_settings_file(args.settings)

    images_prefix = os.path.join("frames", "camera0*")
    cmtx0, dist0 = calibrate_camera_for_intrinsic_parameters(images_prefix)
    save_camera_intrinsics(cmtx0, dist0, "camera0")

    images_prefix = os.path.join("frames", "camera1*")
    cmtx1, dist1 = calibrate_camera_for_intrinsic_parameters(images_prefix)
    save_camera_intrinsics(cmtx1, dist1, "camera1")

    frames_prefix_c0 = os.path.join("frames_pair", "camera0*")
    frames_prefix_c1 = os.path.join("frames_pair", "camera1*")
    R, T = stereo_calibrate(cmtx0, dist0, cmtx1, dist1, frames_prefix_c0, frames_prefix_c1)

    R0 = np.eye(3, dtype=np.float32)
    T0 = np.array([0.0, 0.0, 0.0]).reshape((3, 1))

    save_extrinsic_calibration_parameters(R0, T0, R, T)

    if not args.skip_check:
        if args.check_jetson:
            check_calibration_jetson(
                args.host,
                9999,
                9994,
                cmtx0,
                R0,
                T0,
                cmtx1,
                R,
                T,
                zshift=60.0,
            )
        else:
            camera0_data = [cmtx0, dist0, R0, T0]
            camera1_data = [cmtx1, dist1, R, T]
            check_calibration("camera0", camera0_data, "camera1", camera1_data, _zshift=60.0)

    if args.world_frame_index is not None:
        idx = args.world_frame_index
        image_path0 = os.path.join("frames_pair", f"camera0_{idx}.png")
        image_path1 = os.path.join("frames_pair", f"camera1_{idx}.png")

        if not os.path.exists(image_path0) or not os.path.exists(image_path1):
            raise FileNotFoundError(
                "World origin images not found. "
                f"Expected {image_path0} and {image_path1}."
            )

        R_W0, T_W0 = get_world_space_origin(cmtx0, dist0, image_path0)
        R_W1, T_W1 = get_cam1_to_world_transforms(
            cmtx0,
            dist0,
            R_W0,
            T_W0,
            cmtx1,
            dist1,
            R,
            T,
            image_path0,
            image_path1,
        )

        save_extrinsic_calibration_parameters(
            R_W0,
            T_W0,
            R_W1,
            T_W1,
            prefix="world_to_",
        )
