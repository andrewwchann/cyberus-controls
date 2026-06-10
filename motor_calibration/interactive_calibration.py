#!/usr/bin/env python3
"""
Interactive calibration flow for per-leg gait optimization CSVs.

Flow per leg:
1) Read current servo positions for the leg and show them.
2) Wait for the user to enter those positions into the Hiwonder app.
3) Show the target pose image in the terminal (ASCII if possible).
4) Prompt for the calibrated PWM offsets from the app.
5) Generate a per-leg CSV using the appropriate calculator script.
"""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Dict, Tuple

if sys.platform == "win32":
    import msvcrt
else:
    import termios
    import tty

import read_cervo_pos
import calculator_left_legs
import calculator_right_legs


LEG_ORDER = ["front_left", "back_left", "front_right", "back_right"]
LEFT_LEGS = {"front_left", "back_left"}


def _render_image_ascii(image_path: Path, max_width: int = 100) -> bool:
    try:
        from PIL import Image
    except ImportError:
        return False

    if not image_path.exists():
        return False

    img = Image.open(image_path).convert("L")
    width, height = img.size
    if width == 0 or height == 0:
        return False

    aspect = height / width
    new_width = min(max_width, width)
    new_height = max(1, int(new_width * aspect * 0.55))
    img = img.resize((new_width, new_height))

    pixels = img.getdata()
    chars = " .:-=+*#%@"
    scale = len(chars) - 1

    lines = []
    for y in range(new_height):
        row = []
        for x in range(new_width):
            val = pixels[y * new_width + x]
            row.append(chars[int(val / 255 * scale)])
        lines.append("".join(row))

    print("\n".join(lines))
    return True


def _render_image_chafa(image_path: Path, max_width: int = 100) -> bool:
    if not image_path.exists():
        return False

    chafa = shutil.which("chafa")
    if not chafa:
        return False

    try:
        subprocess.run(
            [chafa, "--size", f"{max_width}x", str(image_path)],
            check=True,
        )
        return True
    except subprocess.CalledProcessError:
        return False


def _find_image(image_dir: Path, leg: str) -> Path | None:
    for ext in (".png", ".jpg", ".jpeg"):
        candidate = image_dir / f"{leg}{ext}"
        if candidate.exists():
            return candidate
    return None


def _read_key() -> str:
    """Read one keypress without waiting for Enter."""
    if sys.platform == "win32":
        ch = msvcrt.getwch()
    else:
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            ch = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
    if ch in ("\r", "\n"):
        return "\r"
    return ch.lower()


def _prompt_offset(label: str, servo_id: int) -> float:
    while True:
        raw = input(f"Enter calibrated PWM offset for {label} (servo ID {servo_id}): ").strip()
        try:
            return float(raw)
        except ValueError:
            print("Invalid number format. Try again.")


def _prompt_offsets(leg: str, theta1_id: int, theta2_id: int) -> Tuple[float, float]:
    print(f"Now enter offsets one at a time for {leg}.")
    t1 = _prompt_offset("theta1", theta1_id)
    t2 = _prompt_offset("theta2", theta2_id)
    return t1, t2


def _process_leg(
    leg: str,
    base_csv: Path,
    output_dir: Path,
    output_name_pattern: str,
    image_dir: Path,
    port: str,
    baud: int,
    max_width: int,
) -> None:
    servo_ids = read_cervo_pos.LEG_SERVO_IDS[leg]
    theta1_id = servo_ids["theta1"]
    theta2_id = servo_ids["theta2"]
    ids = [theta1_id, theta2_id]

    print(f"\n=== {leg.upper()} ===")
    print(f"theta1 -> servo ID {theta1_id}")
    print(f"theta2 -> servo ID {theta2_id}")
    positions = read_cervo_pos.read_positions(port, baud, ids, verbose=True)
    if not positions:
        print("Failed to read positions. Skipping this leg.")
        return

    # input("Enter those values into the Hiwonder Bus Servo Control app, then press Enter to continue...")
    # print("\nNow that you have the leg ready to move into calibration position you can click the slider in the control app and use the left and right arrow keys to move the motors.")
    
    print("\nNext I am going to show you the target pose (mechanical failure) image for this leg. Move the motor until it matches the pose as closely as possible, then press Enter to continue...")
    image_path = _find_image(image_dir, leg)
    if image_path:
        print(f"Target pose image: {image_path}")
        if not _render_image_chafa(image_path, max_width=max_width):
            if not _render_image_ascii(image_path, max_width=max_width):
                print("(Unable to render image in terminal; open it manually.)")
    else:
        print(f"No pose image found for {leg} in {image_dir}.")
    
    print("Now that you have the motor positions of the leg, move the leg to the mechanical failure position")
    cur_id = theta1_id
    print("Press a/d to decrease/increase the motor position")
    print("Press s to switch motors, Enter to save and continue")
    while True:
        cmd = _read_key()
        if cmd == "a":
            positions[cur_id] -= 5
            read_cervo_pos.send_positions(
                port, baud, [(cur_id, positions[cur_id])], duration_ms=100, verbose=False
            )
            print(f"Motor {cur_id}: {positions[cur_id]}")
        elif cmd == "d":
            positions[cur_id] += 5
            read_cervo_pos.send_positions(
                port, baud, [(cur_id, positions[cur_id])], duration_ms=100, verbose=False
            )
            print(f"Motor {cur_id}: {positions[cur_id]}")
        elif cmd == "s":
            cur_id = theta1_id if cur_id == theta2_id else theta2_id
            print(f"Switched to motor {cur_id} (position {positions[cur_id]})")
        elif cmd in ("\r", "\n"):
            print(f"Saved motor {theta1_id} position: {positions[theta1_id]}")
            print(f"Saved motor {theta2_id} position: {positions[theta2_id]}")
            break
    # t1_offset, t2_offset = _prompt_offsets(leg, theta1_id, theta2_id)
    t1_offset, t2_offset = positions[theta1_id], positions[theta2_id]

    output_dir.mkdir(parents=True, exist_ok=True)
    output_name = output_name_pattern.format(leg=leg)
    output_path = output_dir / output_name

    if leg in LEFT_LEGS:
        calculator_left_legs.process_csv(base_csv, output_path, t1_offset, t2_offset)
    else:
        calculator_right_legs.process_csv(base_csv, output_path, t1_offset, t2_offset)

    print(f"Wrote {output_path}")


def main() -> int:
    parser = argparse.ArgumentParser(description="Interactive leg calibration flow.")
    parser.add_argument("--port", default=read_cervo_pos.DEFAULT_PORT)
    parser.add_argument("--baud", type=int, default=read_cervo_pos.DEFAULT_BAUD)
    parser.add_argument(
        "--input-csv",
        type=Path,
        default=Path(__file__).resolve().parent / "gait_optimization_output.csv",
        help="Base CSV used for generating per-leg output.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path(__file__).resolve().parent / "new-calibrated-csvs",
        help="Directory to place generated per-leg CSVs.",
    )
    parser.add_argument(
        "--output-name",
        default="gait_optimization_output_{leg}.csv",
        help="Output filename pattern (use {leg} placeholder).",
    )
    parser.add_argument(
        "--image-dir",
        type=Path,
        default=Path(__file__).resolve().parent / "calibration-images",
        help="Folder containing pose images named by leg.",
    )
    parser.add_argument(
        "--max-width",
        type=int,
        default=100,
        help="Max character width for ASCII image display.",
    )

    args = parser.parse_args()

    if not args.input_csv.exists():
        print(f"Base CSV not found: {args.input_csv}")
        return 1

    if "{leg}" not in args.output_name:
        print("Output name pattern must include {leg} placeholder.")
        return 1

    for leg in LEG_ORDER:
        _process_leg(
            leg=leg,
            base_csv=args.input_csv,
            output_dir=args.output_dir,
            output_name_pattern=args.output_name,
            image_dir=args.image_dir,
            port=args.port,
            baud=args.baud,
            max_width=args.max_width,
        )

    print("Calibration complete.")
    # print("Moving all legs to gait 0")
    # for leg in LEG_ORDER:
    #     servo_ids = read_cervo_pos.LEG_SERVO_IDS[leg]
    #     theta1_id = servo_ids["theta1"]
    #     theta2_id = servo_ids["theta2"]
    #     read_cervo_pos.calibrate_servos(
    #         duration_ms=1000,
    #         only_ids=[theta1_id, theta2_id],
    #     )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
