"""
Four-leg walk script with gait offsets and stance/swing timing remap.

This version keeps the full CSV data and does NOT skip points.
Instead of editing the CSV, it remaps the gait timing:

Original CSV timing:
    0–50%   = stance / foot on ground
    50–100% = swing / foot in air

New timing:
    0–STANCE_PERCENT     = stance / foot on ground
    STANCE_PERCENT–100%  = swing / foot in air

Example:
    STANCE_PERCENT = 90.0

    New 0–75% maps to old CSV 0–50%
    New 75–100% maps to old CSV 50–100%

This makes the foot stay on the ground longer while keeping the same
original motor-position curve shape.
"""

import csv
import os
import threading
import time
import serial
import read_cervo_pos

#-------- Edit these parameters to change the gait and timing. --------
SERIAL_PORT = "/dev/ttyTHS1"
BAUD = 9600

# Full gait cycle time in seconds.
# Larger = slower walking.
# Smaller = faster walking.
CYCLE_S = 0.20 #originally 2.5

# This controls the stance/swing balance.
# 70.0 = 70% ground, 30% air
# 75.0 = 75% ground, 25% air
# 80.0 = 80% ground, 20% air
# 85 for tol 0.7
STANCE_PERCENT = 85

# how many milliseconds to wait between sending servo commands
# sending commands too fast can cause the robot to jitter, this helps smooth it out
# but setting it too high will mess up the walking too
MIN_STEP_MS = 10

# STRIDE > 1 skips CSV rows
# 
STRIDE = 1

# 0 means infinite walking
REPEAT = 0

START_BASE_PERCENT = 50.0  # makes back_right start around swing
START_STANCE_MOVE_MS = 1000
START_STANCE_HOLD_S = 1.0

GAIT_FILES = {
    "front_left": "./csv_cut/gait_optimization_output_front_left.csv",
    "front_right": "./csv_cut/gait_optimization_output_front_right.csv",
    "back_left": "./csv_cut/gait_optimization_output_back_left.csv",
    "back_right": "./csv_cut/gait_optimization_output_back_right.csv",
}

LEG_SERVO_IDS = {
    "front_left": {"theta1": 2, "theta2": 3},
    "front_right": {"theta1": 5, "theta2": 6},
    "back_left": {"theta1": 8, "theta2": 9},
    "back_right": {"theta1": 12, "theta2": 11},
}

# Intended sequence:
# front_right -> back_left -> front_left -> back_right
#
# These offsets are fractions of the full gait cycle.
# With STANCE_PERCENT = 75%, the swing phase is the last 25%
# of each leg's local cycle.
PHASE_OFFSETS = {
    "front_right": 0.00,
    "back_left": 0.25,
    "front_left": 0.50,
    "back_right": 0.75,
}
#------------------------------------------------------------------------

def load_gait_rows(csv_path):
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


def load_all_gaits():
    base_dir = os.path.dirname(__file__)
    gaits = {}

    for leg, filename in GAIT_FILES.items():
        csv_path = os.path.join(base_dir, filename)

        if not os.path.exists(csv_path):
            raise FileNotFoundError(f"Missing gait CSV for {leg}: {csv_path}")

        rows = load_gait_rows(csv_path)

        if len(rows) < 2:
            raise ValueError(f"Not enough valid rows in {csv_path}")

        rows = rows[::max(STRIDE, 1)]

        if len(rows) < 2:
            raise ValueError(f"Not enough rows after stride for {leg}")

        gaits[leg] = rows

    return gaits


def remap_gait_percent(new_percent, stance_percent=75.0):
    """
    Remap the new desired gait timing onto the original CSV timing.

    Original CSV:
        0–50%   = stance
        50–100% = swing

    New gait:
        0–stance_percent = stance
        stance_percent–100 = swing

    This preserves the original curve shape while changing how much
    time the robot spends in stance vs swing.
    """

    new_percent = new_percent % 100.0

    if not 50.0 <= stance_percent < 100.0:
        raise ValueError("stance_percent should be between 50.0 and 100.0")

    if new_percent < stance_percent:
        # Stretch original 0–50% stance over new 0–stance_percent.
        old_percent = 50.0 * (new_percent / stance_percent)
    else:
        # Compress original 50–100% swing over new stance_percent–100%.
        old_percent = 50.0 + 50.0 * (
            (new_percent - stance_percent) / (100.0 - stance_percent)
        )

    return old_percent


def interpolate_pwm(rows, percent):
    """
    Interpolate PWM_t1 and PWM_t2 from the gait CSV using Percent_para.

    rows:
        list of (percent, pwm_t1, pwm_t2)

    percent:
        desired gait percentage from 0 to 100
    """

    if not rows:
        return None

    percents = [row[0] for row in rows]
    pwm_t1 = [row[1] for row in rows]
    pwm_t2 = [row[2] for row in rows]

    if len(rows) == 1:
        return int(round(pwm_t1[0])), int(round(pwm_t2[0]))

    percent = percent % 100.0

    # Extend the curve so that interpolation wraps cleanly from 100 back to 0.
    extended_percents = percents + [percents[0] + 100.0]
    extended_t1 = pwm_t1 + [pwm_t1[0]]
    extended_t2 = pwm_t2 + [pwm_t2[0]]

    # If CSV starts above 0 and percent is below that, wrap it forward.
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

    # Fallback, should rarely happen.
    return int(round(pwm_t1[-1])), int(round(pwm_t2[-1]))


def build_servo_positions(gaits, base_percent):
    """
    Build one bulk servo command list for all four legs at this timestep.
    """

    servo_positions = []

    for leg, rows in gaits.items():
        phase = PHASE_OFFSETS[leg]
        leg_start_percent = phase * 100.0

        # Continuous wrapped local gait phase for this leg.
        # This is cleaner than holding legs at 0% before their start offset.
        leg_percent = (base_percent - leg_start_percent) % 100.0

        # Remap timing so stance is longer and swing is shorter.
        remapped_percent = remap_gait_percent(
            leg_percent,
            stance_percent=STANCE_PERCENT,
        )

        pwm_pair = interpolate_pwm(rows, remapped_percent)
        if pwm_pair is None:
            continue

        pwm_t1, pwm_t2 = pwm_pair

        servo_ids = LEG_SERVO_IDS[leg]
        servo_positions.append((servo_ids["theta1"], pwm_t1))
        servo_positions.append((servo_ids["theta2"], pwm_t2))

    return servo_positions


def print_gait_debug(gaits, steps_per_cycle, step_ms):
    print("Loaded gaits:")
    for leg, rows in gaits.items():
        print(f"  {leg}: {len(rows)} rows")

    print()
    print(f"CYCLE_S={CYCLE_S}")
    print(f"STANCE_PERCENT={STANCE_PERCENT}")
    print(f"SWING_PERCENT={100.0 - STANCE_PERCENT}")
    print(f"STRIDE={STRIDE}")
    print(f"steps_per_cycle={steps_per_cycle}")
    print(f"step_ms={step_ms}")
    print()
    print("Sequence:")
    print("  front_right -> back_left -> front_left -> back_right")
    print()
    print("Phase offsets:")
    for leg, phase in PHASE_OFFSETS.items():
        print(f"  {leg}: {phase * 100.0:.1f}%")
    print()


def calibrate_to_gait_start():
    """
    Optional calibration step using your existing motor_server.
    This keeps your previous behavior.
    """

    try:
        import motor_server

        print("Calibrating servos to gait start...")

        for leg in ["front_right", "back_left", "front_left", "back_right"]:
            servo_ids = LEG_SERVO_IDS[leg]
            only_ids = [servo_ids["theta1"], servo_ids["theta2"]]

            print(f"  Calibrating {leg} IDs {only_ids}")

            motor_server.calibrate_servos(
                port=SERIAL_PORT,
                baud=BAUD,
                duration_ms=1000,
                only_ids=only_ids,
            )

        time.sleep(1)
        print("Calibration complete.\n")

    except ImportError:
        print("Warning: Could not import motor_server for calibration. Skipping.")

def _wait_or_stop(stop_event, seconds):
    if stop_event is None:
        time.sleep(seconds)
        return False
    return stop_event.wait(seconds)


def move_to_start_stance(ser, gaits, stop_event=None):
    """
    Slowly move all legs to the exact first walking pose.

    This uses START_BASE_PERCENT and PHASE_OFFSETS so the robot moves
    into the same pose that the walking loop will start from.

    Example:
        START_BASE_PERCENT = 50.0

    With these phase offsets:
        front_right: 0%
        back_left:   25%
        front_left:  50%
        back_right:  75%

    The starting local leg phases become:
        front_right: 50%
        back_left:   25%
        front_left:  0%
        back_right:  75%

    So back_right starts in the swing/air part if STANCE_PERCENT = 75.
    """

    print(f"Moving all legs slowly to first walking pose at base {START_BASE_PERCENT}%...")

    servo_positions = []

    for leg, rows in gaits.items():
        phase = PHASE_OFFSETS[leg]
        leg_start_percent = phase * 100.0

        # This matches the walking loop's phase math.
        leg_percent = (START_BASE_PERCENT - leg_start_percent) % 100.0

        # Apply the stance/swing remap so this startup pose matches walking.
        remapped_percent = remap_gait_percent(
            leg_percent,
            stance_percent=STANCE_PERCENT,
        )

        print(
            f"  {leg}: leg_percent={leg_percent:.1f}%, "
            f"csv_percent={remapped_percent:.1f}%"
        )

        pwm_pair = interpolate_pwm(rows, remapped_percent)
        if pwm_pair is None:
            continue

        pwm_t1, pwm_t2 = pwm_pair
        servo_ids = LEG_SERVO_IDS[leg]

        servo_positions.append((servo_ids["theta1"], pwm_t1))
        servo_positions.append((servo_ids["theta2"], pwm_t2))

    if servo_positions:
        packet = read_cervo_pos.build_move_packet(
            servo_positions,
            duration_ms=START_STANCE_MOVE_MS,
        )
        ser.write(packet)
        ser.flush()

    if _wait_or_stop(stop_event, START_STANCE_MOVE_MS / 1000.0):
        return False

    print(f"Holding first walking pose for {START_STANCE_HOLD_S} seconds...")
    if _wait_or_stop(stop_event, START_STANCE_HOLD_S):
        return False

    return True

def run_walk(stop_event=None, gaits=None):
    # calibrate_to_gait_start()
    # gaits = load_all_gaits()
    
    if gaits is not None:
        print("[GAIT] Using provided gait data.")
    else:
        print("[GAIT] No valid gait data provided.")
        return
        

    # Use longest gait length for percent-based interpolation.
    # This does not mean we are stepping row-by-row directly.
    # It just decides how many command updates happen per cycle.
    steps_per_cycle = max(len(rows) for rows in gaits.values())

    step_ms = max(
        int((CYCLE_S * 1000.0) / steps_per_cycle),
        MIN_STEP_MS,
    )

    print_gait_debug(gaits, steps_per_cycle, step_ms)

    start_step = int((START_BASE_PERCENT / 100.0) * steps_per_cycle)

    os.makedirs("./gait/gait_data", exist_ok=True)
    _gait_log_path = f"./gait/gait_data/gait_{int(time.time())}.csv"
    _gait_log_file = open(_gait_log_path, "w", newline="")
    _gait_writer = csv.writer(_gait_log_file)
    _LEG_ORDER = ["front_left", "front_right", "back_left", "back_right"]
    _LEG_ABBREV = {"front_left": "FL", "front_right": "FR", "back_left": "BL", "back_right": "BR"}
    _gait_writer.writerow(
        ["timestamp_ns", "step", "base_pct"] +
        [f"{_LEG_ABBREV[l]}_{s}" for l in _LEG_ORDER for s in ["leg_pct", "remapped_pct", "in_swing"]]
    )
    print(f"[GAIT] Logging to {_gait_log_path}")

    try:
        with serial.Serial(SERIAL_PORT, BAUD, timeout=0.05) as ser:
            time.sleep(0.2)
            ser.reset_input_buffer()

            # Move slowly to the exact pose the walking loop will start from.
            if not move_to_start_stance(ser, gaits, stop_event=stop_event):
                print("[GAIT] Stop requested before walking loop.")
                return

            if REPEAT == 0:
                print("Starting sequence infinite. Press Ctrl+C to stop.")

                global_step = start_step

                while stop_event is None or not stop_event.is_set():
                    # if stop_event is not None and stop_event.is_set():
                    #     print("[GAIT] Stop requested during walking loop.")
                    #     return
                    base_percent = (global_step / steps_per_cycle) * 100.0
                    _ts = time.time_ns()
                    _row = [_ts, global_step, round(base_percent, 4)]
                    for _leg in _LEG_ORDER:
                        _lp = (base_percent - PHASE_OFFSETS[_leg] * 100.0) % 100.0
                        _rp = remap_gait_percent(_lp, STANCE_PERCENT)
                        _row += [round(_lp, 4), round(_rp, 4), 1 if _lp >= STANCE_PERCENT else 0]
                    _gait_writer.writerow(_row)

                    servo_positions = build_servo_positions(
                        gaits,
                        base_percent,
                    )

                    if servo_positions:
                        packet = read_cervo_pos.build_move_packet(
                            servo_positions,
                            duration_ms=step_ms,
                        )
                        ser.write(packet)
                        ser.flush()

                    if _wait_or_stop(stop_event, step_ms / 1000.0):
                        print("[GAIT] Stop requested during walking loop.")
                        return
                    global_step += 1
                    

            else:
                print(f"Starting sequence for {REPEAT} cycles.")

                total_steps = steps_per_cycle * REPEAT

                for i in range(total_steps + 1):
                    if stop_event is not None and stop_event.is_set():
                        print("[GAIT] Stop requested during walking loop.")
                        return
                    global_step = start_step + i
                    base_percent = (global_step / steps_per_cycle) * 100.0
                    _ts = time.time_ns()
                    _row = [_ts, global_step, round(base_percent, 4)]
                    for _leg in _LEG_ORDER:
                        _lp = (base_percent - PHASE_OFFSETS[_leg] * 100.0) % 100.0
                        _rp = remap_gait_percent(_lp, STANCE_PERCENT)
                        _row += [round(_lp, 4), round(_rp, 4), 1 if _lp >= STANCE_PERCENT else 0]
                    _gait_writer.writerow(_row)

                    servo_positions = build_servo_positions(
                        gaits,
                        base_percent,
                    )

                    if servo_positions:
                        packet = read_cervo_pos.build_move_packet(
                            servo_positions,
                            duration_ms=step_ms,
                        )
                        ser.write(packet)
                        ser.flush()

                    if _wait_or_stop(stop_event, step_ms / 1000.0):
                        print("[GAIT] Stop requested during walking loop.")
                        return

    finally:
        _gait_log_file.close()
        print(f"[GAIT] Saved {_gait_log_path}")

    print("Walk complete.")


def main():
    try:
        files = load_all_gaits()
        run_walk(files)

    except serial.SerialException as exc:
        print(f"Serial error: {exc}")
        print("Make sure motor_server.py is not running.")

    except KeyboardInterrupt:
        print("Interrupted.")


if __name__ == "__main__":
    main()