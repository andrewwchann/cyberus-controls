# 100% generated less goooo

import argparse
import cv2
import glob
import os
import re

RECORDINGS_DIR = os.path.join(os.path.dirname(__file__), "recordings")
OUTPUT_DIR = os.path.join(os.path.dirname(__file__), "output")
OUTPUT_NAME_TEMPLATE = "output_preview_{label}.avi"

FPS = 20

# Set both to None to keep full resolution.
# For 3280x2464 frames, MAX_WIDTH=1280 gives about 1280x960.
MAX_WIDTH = 1280
MAX_HEIGHT = None

ADD_LABELS = True


def find_recording_dir(preferred_name=None):
    if not os.path.exists(RECORDINGS_DIR):
        raise FileNotFoundError(f"Recordings directory does not exist: {RECORDINGS_DIR}")

    if preferred_name:
        preferred_path = os.path.join(RECORDINGS_DIR, preferred_name)
        if os.path.isdir(preferred_path):
            return preferred_path
        print(f"Recording '{preferred_name}' not found, using latest instead")

    entries = [
        e for e in os.listdir(RECORDINGS_DIR)
        if os.path.isdir(os.path.join(RECORDINGS_DIR, e))
    ]

    if not entries:
        raise FileNotFoundError(f"No recording directories found in {RECORDINGS_DIR}")

    entries.sort()

    if len(entries) > 1:
        print(f"Multiple recordings found, using: {entries[-1]}")

    return os.path.join(RECORDINGS_DIR, entries[-1])


def find_latest_recording_dir(label):
    if not os.path.exists(RECORDINGS_DIR):
        raise FileNotFoundError(f"Recordings directory does not exist: {RECORDINGS_DIR}")

    entries = [
        e for e in os.listdir(RECORDINGS_DIR)
        if os.path.isdir(os.path.join(RECORDINGS_DIR, e)) and e.endswith(f"_{label}")
    ]

    if not entries:
        raise FileNotFoundError(f"No recording directories found for {label} in {RECORDINGS_DIR}")

    entries.sort()
    return os.path.join(RECORDINGS_DIR, entries[-1])


def get_sorted_frames(recording_dir):
    pattern = os.path.join(recording_dir, "snapshot_*_gray.png")
    files = glob.glob(pattern)

    def frame_number(path):
        match = re.search(r"snapshot_(\d+)_", os.path.basename(path))
        return int(match.group(1)) if match else -1

    return sorted(files, key=frame_number)


def get_output_size(original_w, original_h, max_width=None, max_height=None):
    scale = 1.0

    if max_width is not None:
        scale = min(scale, max_width / original_w)

    if max_height is not None:
        scale = min(scale, max_height / original_h)

    output_w = int(original_w * scale)
    output_h = int(original_h * scale)

    # Many video codecs prefer even dimensions.
    output_w -= output_w % 2
    output_h -= output_h % 2

    if output_w <= 0 or output_h <= 0:
        raise ValueError(f"Invalid output size: {output_w}x{output_h}")

    return output_w, output_h


def label_frame(frame, count):
    text = f"Frame {count:03d}"
    font = cv2.FONT_HERSHEY_SIMPLEX

    h, w = frame.shape[:2]

    # Scale label based on image width.
    scale = max(0.7, w / 900.0)
    thickness = max(2, int(w / 450))

    color = (255, 255, 255)
    shadow = (0, 0, 0)

    x = max(20, int(w * 0.03))
    y = max(50, int(h * 0.08))
    pos = (x, y)

    cv2.putText(frame, text, pos, font, scale, shadow, thickness + 3, cv2.LINE_AA)
    cv2.putText(frame, text, pos, font, scale, color, thickness, cv2.LINE_AA)

    return frame


def write_video_for_dir(recording_dir, label):
    frames = get_sorted_frames(recording_dir)

    if not frames:
        raise FileNotFoundError(f"No snapshot PNGs found in {recording_dir}")

    print(f"Found {len(frames)} frames in {recording_dir}")

    sample = cv2.imread(frames[0], cv2.IMREAD_GRAYSCALE)
    if sample is None:
        raise IOError(f"Could not read first frame: {frames[0]}")

    original_h, original_w = sample.shape
    output_w, output_h = get_output_size(
        original_w,
        original_h,
        max_width=MAX_WIDTH,
        max_height=MAX_HEIGHT,
    )

    print(f"Original size: {original_w}x{original_h}")
    print(f"Output size:   {output_w}x{output_h}")
    print(f"FPS:           {FPS}")

    os.makedirs(OUTPUT_DIR, exist_ok=True)
    output_path = os.path.join(OUTPUT_DIR, OUTPUT_NAME_TEMPLATE.format(label=label))

    fourcc = cv2.VideoWriter_fourcc(*"MJPG")
    writer = cv2.VideoWriter(
        output_path,
        fourcc,
        FPS,
        (output_w, output_h),
        isColor=True,
    )

    if not writer.isOpened():
        raise RuntimeError(
            "VideoWriter failed to open. Try a different codec/container, "
            "such as XVID with .avi or mp4v with .mp4."
        )

    written = 0

    for path in frames:
        gray = cv2.imread(path, cv2.IMREAD_GRAYSCALE)

        if gray is None:
            print(f"Warning: could not read {path}, skipping")
            continue

        h, w = gray.shape

        if w != original_w or h != original_h:
            print(f"Warning: size mismatch in {path}: {w}x{h}, skipping")
            continue

        if (w, h) != (output_w, output_h):
            gray = cv2.resize(gray, (output_w, output_h), interpolation=cv2.INTER_AREA)

        bgr = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

        if ADD_LABELS:
            bgr = label_frame(bgr, written)

        writer.write(bgr)
        written += 1

    writer.release()

    if written == 0:
        raise RuntimeError("No frames were written to the video.")

    print(f"Wrote {written} frames")
    print(f"Video saved to: {output_path}")


def main():
    cam0_dir = find_latest_recording_dir("cam0")
    cam1_dir = find_latest_recording_dir("cam1")

    print(f"Latest cam0 recording: {cam0_dir}")
    print(f"Latest cam1 recording: {cam1_dir}")

    write_video_for_dir(cam0_dir, "cam0")
    write_video_for_dir(cam1_dir, "cam1")


if __name__ == "__main__":
    main()