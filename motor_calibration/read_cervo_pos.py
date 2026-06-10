#!/usr/bin/env python3
"""
Simple Hiwonder bus servo position reader.

Does NOT move servos.
Only sends CMD_MULT_SERVO_POS_READ and prints raw returned positions.

Default:
  port = /dev/ttyTHS1
  baud = 9600

Run:
    python3 read_cervo_pos.py read --ids 1 2 3

Move:
    python3 read_cervo_pos.py move --pairs 1:500 2:600 --duration 800

All 12:
    python3 read_cervo_pos.py read --ids 1 2 3 4 5 6 7 8 9 10 11 12
"""

import argparse
import csv
import math
import os
import time
import serial


DEFAULT_PORT = "/dev/ttyTHS1"
DEFAULT_BAUD = 9600

HEADER = b"\x55\x55"
CMD_MULT_SERVO_POS_READ = 0x15
CMD_SERVO_MOVE = 0x03

GAIT_FILES = {
    "front_left": "gait_optimization_output_front_left.csv",
    "front_right": "gait_optimization_output_front_right.csv",
    "back_left": "gait_optimization_output_back_left.csv",
    "back_right": "gait_optimization_output_back_right.csv",
}

LEG_SERVO_IDS = {
    "front_left": {"theta1": 2, "theta2": 3},
    "front_right": {"theta1": 5, "theta2": 6},
    "back_left": {"theta1": 8, "theta2": 9},
    "back_right": {"theta1": 12, "theta2": 11},
}

PHASE_OFFSETS = {
    "front_right": 0.00,
    "back_left": 0.25,
    "front_left": 0.50,
    "back_right": 0.75,
}

START_BASE_PERCENT = 50.0
STANCE_PERCENT = 85.0
RAISED_PERCENT = 75.0


def build_read_packet(servo_ids):
    count = len(servo_ids)

    packet = bytearray()
    packet.extend(HEADER)
    packet.append(count + 3)              # length
    packet.append(CMD_MULT_SERVO_POS_READ)
    packet.append(count)

    for sid in servo_ids:
        packet.append(sid)

    return packet


def build_move_packet(servo_positions, duration_ms):
    count = len(servo_positions)

    packet = bytearray()
    packet.extend(HEADER)
    packet.append((count * 3) + 5)  # length
    packet.append(CMD_SERVO_MOVE)
    packet.append(count)
    packet.extend(int(duration_ms).to_bytes(2, "little"))

    for sid, pos in servo_positions:
        packet.append(sid)
        packet.extend(int(pos).to_bytes(2, "little"))

    return packet


def read_exact(ser, n, timeout_s=1.0):
    deadline = time.time() + timeout_s
    data = bytearray()

    while len(data) < n and time.time() < deadline:
        chunk = ser.read(n - len(data))
        if chunk:
            data.extend(chunk)

    return bytes(data)


def read_packet(ser, timeout_s=1.0):
    deadline = time.time() + timeout_s

    # Find header: 55 55
    prev = b""
    while time.time() < deadline:
        b = ser.read(1)
        if not b:
            continue

        if prev == b"\x55" and b == b"\x55":
            break

        prev = b
    else:
        return None

    length_b = read_exact(ser, 1, timeout_s)
    if len(length_b) != 1:
        return None

    length = length_b[0]

    rest = read_exact(ser, length - 1, timeout_s)
    if len(rest) != length - 1:
        return None

    return HEADER + length_b + rest


def parse_position_reply(reply):
    """
    Expected:
      55 55 length 15 count id pos_low pos_high id pos_low pos_high ...
    """
    if reply is None:
        return {}

    if len(reply) < 5:
        return {}

    if reply[0:2] != HEADER:
        return {}

    if reply[3] != CMD_MULT_SERVO_POS_READ:
        return {}

    count = reply[4]
    positions = {}

    index = 5
    for _ in range(count):
        if index + 2 >= len(reply):
            break

        sid = reply[index]
        pos_low = reply[index + 1]
        pos_high = reply[index + 2]
        pos = pos_low | (pos_high << 8)

        positions[sid] = pos
        index += 3

    return positions


def read_positions(port, baud, servo_ids, timeout_s=1.0, verbose=True):
    packet = build_read_packet(servo_ids)

    if verbose:
        print(f"Opening {port} at {baud} baud")
        print(f"Reading servo IDs: {servo_ids}")
        print(f"TX: {packet.hex(' ')}")

    try:
        with serial.Serial(port, baud, timeout=0.05) as ser:
            time.sleep(0.2)
            ser.reset_input_buffer()

            ser.write(packet)
            ser.flush()

            reply = read_packet(ser, timeout_s=timeout_s)

            if reply is None:
                if verbose:
                    print("RX: no reply")
                return

            if verbose:
                print(f"RX: {reply.hex(' ')}")

            positions = parse_position_reply(reply)

            if not positions:
                if verbose:
                    print("Could not parse servo positions.")
                return

            if verbose:
                print()
                print("Servo positions:")
                for sid in servo_ids:
                    if sid in positions:
                        print(f"Servo {sid}: {positions[sid]}")
                    else:
                        print(f"Servo {sid}: no response")
            
            return positions

    except serial.SerialException as e:
        if verbose:
            print("Serial error:")
            print(e)
            print()
            print("Make sure motor_server.py is not running and using the same serial port.")


def read_hiwonder_positions(args):
    return read_positions(args.port, args.baud, args.ids)


def _find_gait_base_dir():
    base_dir = os.path.dirname(__file__)
    candidates = [
        os.path.join(base_dir, "new-calibrated-csvs"),
        os.path.join(base_dir, "csv_cut"),
        os.path.join(base_dir, "csv_full"),
        base_dir,
    ]
    for candidate in candidates:
        if os.path.isdir(candidate):
            return candidate
    return base_dir


def _load_gait_rows(csv_path):
    rows = []

    with open(csv_path, "r", newline="") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            try:
                percent = float(row["Percent_para"])
                pwm_t1 = float(row["PWM_t1"])
                pwm_t2 = float(row["PWM_t2"])
            except (ValueError, KeyError):
                continue

            rows.append((percent, pwm_t1, pwm_t2))

    rows.sort(key=lambda item: item[0])
    return rows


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


def _load_all_gaits():
    base_dir = _find_gait_base_dir()
    gaits = {}

    for leg, filename in GAIT_FILES.items():
        csv_path = os.path.join(base_dir, filename)

        if not os.path.exists(csv_path):
            raise FileNotFoundError(f"Missing gait CSV for {leg}: {csv_path}")

        rows = _load_gait_rows(csv_path)

        if len(rows) < 2:
            raise ValueError(f"Not enough valid rows in {csv_path}")

        gaits[leg] = rows

    return gaits


def _remap_gait_percent(new_percent, stance_percent):
    new_percent = new_percent % 100.0

    if not 50.0 <= stance_percent < 100.0:
        raise ValueError("stance_percent should be between 50.0 and 100.0")

    if new_percent < stance_percent:
        old_percent = 50.0 * (new_percent / stance_percent)
    else:
        old_percent = 50.0 + 50.0 * (
            (new_percent - stance_percent) / (100.0 - stance_percent)
        )

    return old_percent


def _interpolate_pwm(rows, percent):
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


def build_pose_with_raised_leg(
    gaits,
    raised_leg,
    base_percent,
    stance_percent,
    raised_percent,
):
    servo_positions = []

    for leg, rows in gaits.items():
        phase = PHASE_OFFSETS[leg]
        leg_start_percent = phase * 100.0
        leg_percent = (base_percent - leg_start_percent) % 100.0

        if leg == raised_leg:
            leg_percent = raised_percent

        remapped_percent = _remap_gait_percent(leg_percent, stance_percent)
        pwm_pair = _interpolate_pwm(rows, remapped_percent)
        if pwm_pair is None:
            continue

        pwm_t1, pwm_t2 = pwm_pair
        servo_ids = LEG_SERVO_IDS[leg]
        servo_positions.append((servo_ids["theta1"], pwm_t1))
        servo_positions.append((servo_ids["theta2"], pwm_t2))

    return servo_positions


def hold_pose_with_raised_leg(args):
    try:
        gaits = _load_all_gaits()
    except (FileNotFoundError, ValueError) as exc:
        print(exc)
        return

    raised_leg = args.raised_leg
    if raised_leg not in GAIT_FILES:
        print(f"Unknown leg: {raised_leg}")
        return

    stance_percent = args.stance_percent
    base_percent = args.base_percent
    raised_percent = args.raised_percent
    if raised_percent is None:
        raised_percent = RAISED_PERCENT

    servo_positions = build_pose_with_raised_leg(
        gaits,
        raised_leg,
        base_percent,
        stance_percent,
        raised_percent,
    )

    if not servo_positions:
        print("No servo positions to send.")
        return

    send_positions(
        args.port,
        args.baud,
        servo_positions,
        duration_ms=args.duration,
        verbose=True,
    )





def _parse_pairs(pairs):
    servo_positions = []
    for pair in pairs:
        try:
            sid_str, pos_str = pair.split(":", 1)
            sid = int(sid_str)
            pos = int(pos_str)
        except ValueError:
            raise ValueError(f"Invalid pair '{pair}'. Use ID:POS like 1:500.")

        servo_positions.append((sid, pos))

    return servo_positions


def send_positions(port, baud, servo_positions, duration_ms=500, verbose=True):
    packet = build_move_packet(servo_positions, duration_ms)

    if verbose:
        print(f"Opening {port} at {baud} baud")
        print(f"Moving servos: {servo_positions}")
        print(f"Duration: {duration_ms} ms")
        print(f"TX: {packet.hex(' ')}")

    try:
        with serial.Serial(port, baud, timeout=0.05) as ser:
            time.sleep(0.2)
            ser.reset_input_buffer()
            ser.write(packet)
            ser.flush()
    except serial.SerialException as e:
        if verbose:
            print("Serial error:")
            print(e)
            print()
            print("Make sure motor_server.py is not running and using the same serial port.")


def send_hiwonder_positions(args):
    try:
        servo_positions = _parse_pairs(args.pairs)
    except ValueError as exc:
        print(exc)
        return
    send_positions(args.port, args.baud, servo_positions, args.duration)


def calibrate_servos(
    port=DEFAULT_PORT,
    baud=DEFAULT_BAUD,
    duration_ms=1000,
    tolerance=3,
    only_ids=None,
):
    base_dir = _find_gait_base_dir()
    target_pwm = {}
    for leg_name, filename in GAIT_FILES.items():
        csv_path = os.path.join(base_dir, filename)
        if not os.path.exists(csv_path):
            print(f"Missing gait CSV: {csv_path}")
            continue

        zero_pwm = _load_gait_zero_pwm(csv_path)
        if not zero_pwm:
            print(f"Could not read gait zero PWM from: {csv_path}")
            continue

        t1_pwm, t2_pwm = zero_pwm
        target_pwm[LEG_SERVO_IDS[leg_name]["theta1"]] = t1_pwm
        target_pwm[LEG_SERVO_IDS[leg_name]["theta2"]] = t2_pwm

    if only_ids:
        only_ids_set = set(only_ids)
        target_pwm = {sid: pwm for sid, pwm in target_pwm.items() if sid in only_ids_set}

    ordered_ids = sorted(target_pwm.keys())
    if not ordered_ids:
        print("No target servos found for calibration.")
        return None

    positions = read_positions(port, baud, ordered_ids, verbose=False)
    if not positions:
        print("Failed to read servo positions for calibration.")
        return None

    moves = []
    for servo_id in ordered_ids:
        current = positions.get(servo_id)
        if current is None:
            print(f"No position for servo {servo_id}")
            continue

        desired = target_pwm[servo_id]
        if abs(current - desired) <= tolerance:
            continue

        moves.append((servo_id, desired))

    if not moves:
        print("Calibration: all target servos already at gait 0.")
        return []

    send_positions(port, baud, moves, duration_ms, verbose=True)
    return moves


def run_calibration(args):
    calibrate_servos(
        port=args.port,
        baud=args.baud,
        duration_ms=args.duration,
        only_ids=args.ids,
    )


def _load_gaits_for_legs(legs, stride=1):
    base_dir = _find_gait_base_dir()
    gaits = {}

    for leg in legs:
        if leg not in GAIT_FILES:
            raise ValueError(f"Unknown leg: {leg}")

        csv_path = os.path.join(base_dir, GAIT_FILES[leg])
        if not os.path.exists(csv_path):
            raise FileNotFoundError(f"Missing gait CSV for {leg}: {csv_path}")

        rows = _load_gait_rows(csv_path)
        rows = rows[::max(stride, 1)]

        if len(rows) < 2:
            raise ValueError(f"Not enough rows for {leg} (stride={stride})")

        gaits[leg] = rows

    return gaits


def _build_gait_servo_positions(gaits, base_percent, legs):
    servo_positions = []

    for leg in legs:
        rows = gaits[leg]
        leg_percent = base_percent % 100.0
        remapped_percent = _remap_gait_percent(leg_percent, STANCE_PERCENT)
        pwm_pair = _interpolate_pwm(rows, remapped_percent)
        if pwm_pair is None:
            continue

        pwm_t1, pwm_t2 = pwm_pair
        servo_ids = LEG_SERVO_IDS[leg]
        servo_positions.append((servo_ids["theta1"], pwm_t1))
        servo_positions.append((servo_ids["theta2"], pwm_t2))

    return servo_positions


def _run_gait_loop(port, baud, gaits, legs, cycle_s, min_step_ms, repeat):
    steps_per_cycle = max(len(rows) for rows in gaits.values())
    step_ms = max(int((cycle_s * 1000.0) / steps_per_cycle), min_step_ms)

    print(f"Gait: legs={legs}, cycle_s={cycle_s}, step_ms={step_ms}, repeat={repeat}")
    for leg in legs:
        print(f"  {leg}: {len(gaits[leg])} rows")

    try:
        with serial.Serial(port, baud, timeout=0.05) as ser:
            time.sleep(0.2)
            ser.reset_input_buffer()

            global_step = 0

            if repeat == 0:
                print("Running indefinitely. Press Ctrl+C to stop.")
                try:
                    while True:
                        base_percent = (global_step / steps_per_cycle) * 100.0
                        servo_positions = _build_gait_servo_positions(
                            gaits, base_percent, legs
                        )
                        if servo_positions:
                            ser.write(build_move_packet(servo_positions, step_ms))
                            ser.flush()
                        time.sleep(step_ms / 1000.0)
                        global_step += 1
                except KeyboardInterrupt:
                    print("\nStopped.")
                return

            total_steps = steps_per_cycle * repeat
            print(f"Running {repeat} cycle(s), {total_steps + 1} steps.")

            for _ in range(total_steps + 1):
                base_percent = (global_step / steps_per_cycle) * 100.0
                servo_positions = _build_gait_servo_positions(
                    gaits, base_percent, legs
                )
                if servo_positions:
                    ser.write(build_move_packet(servo_positions, step_ms))
                    ser.flush()
                time.sleep(step_ms / 1000.0)
                global_step += 1

    except serial.SerialException as exc:
        print("Serial error:")
        print(exc)
        print()
        print("Make sure no other process is using the same serial port.")


def run_gait_cycle(
    legs,
    cycle_s=10.0,
    port=DEFAULT_PORT,
    baud=DEFAULT_BAUD,
    min_step_ms=10,
    stride=1,
    repeat=1,
):
    gaits = _load_gaits_for_legs(legs, stride)
    _run_gait_loop(port, baud, gaits, legs, cycle_s, min_step_ms, repeat)


def run_gait(args):
    legs = [leg for group in args.leg for leg in group]

    try:
        run_gait_cycle(
            legs,
            cycle_s=args.cycle,
            port=args.port,
            baud=args.baud,
            min_step_ms=args.min_step,
            stride=args.stride,
            repeat=args.repeat,
        )
    except (FileNotFoundError, ValueError) as exc:
        print(exc)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default=DEFAULT_PORT)
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD)

    subparsers = parser.add_subparsers(dest="command", required=True)

    read_parser = subparsers.add_parser("read", help="Read servo positions")
    read_parser.add_argument("--ids", nargs="+", type=int, required=True)

    move_parser = subparsers.add_parser("move", help="Move servos to positions")
    move_parser.add_argument("--pairs", nargs="+", required=True)
    move_parser.add_argument("--duration", type=int, default=500)

    calibrate_parser = subparsers.add_parser("calibrate", help="Calibrate to gait 0")
    calibrate_parser.add_argument("--ids", nargs="+", type=int)
    calibrate_parser.add_argument("--duration", type=int, default=500)

    gait_parser = subparsers.add_parser("gait", help="Run one gait cycle")
    gait_parser.add_argument("--leg", action="append", nargs="+", required=True)
    gait_parser.add_argument("--cycle", type=float, default=10.0)
    gait_parser.add_argument("--min-step", type=int, default=10)
    gait_parser.add_argument("--stride", type=int, default=1)
    gait_parser.add_argument("--repeat", type=int, default=1)

    pose_parser = subparsers.add_parser("pose", help="Hold a pose with one leg raised")
    pose_parser.add_argument("--raised-leg", required=True)
    pose_parser.add_argument("--base-percent", type=float, default=START_BASE_PERCENT)
    pose_parser.add_argument("--stance-percent", type=float, default=STANCE_PERCENT)
    pose_parser.add_argument("--raised-percent", type=float, default=RAISED_PERCENT)
    pose_parser.add_argument("--duration", type=int, default=1000)

    args = parser.parse_args()

    if args.command == "read":
        read_hiwonder_positions(args)
    elif args.command == "move":
        send_hiwonder_positions(args)
    elif args.command == "calibrate":
        run_calibration(args)
    elif args.command == "gait":
        run_gait(args)
    elif args.command == "pose":
        hold_pose_with_raised_leg(args)


if __name__ == "__main__":
    main()
