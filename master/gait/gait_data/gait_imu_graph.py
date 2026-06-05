import os
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches

# ── Edit these paths to select which run to plot ──────────────────────────────
BASE_DIR = os.path.dirname(__file__)
GAIT_DIR = BASE_DIR
IMU_DIR = os.path.abspath(os.path.join(BASE_DIR, "..", "..", "imu_data"))
IMU_CSV = None  # leave None to match by name
OUTPUT_DIR = os.path.abspath(os.path.join(BASE_DIR, "..", "gait_imu_graph"))
# ─────────────────────────────────────────────────────────────────────────────

LEGS = ["FL", "FR", "BL", "BR"]
LEG_COLORS = {"FL": "tab:blue", "FR": "tab:orange", "BL": "tab:green", "BR": "tab:red"}

def _find_matching_imu_csv(imu_dir, gait_file):
    if not os.path.isdir(imu_dir):
        raise FileNotFoundError(f"IMU dir not found: {imu_dir}")

    gait_name = os.path.splitext(os.path.basename(gait_file))[0]
    candidates = [
        f
        for f in os.listdir(imu_dir)
        if f.endswith(".csv") and os.path.isfile(os.path.join(imu_dir, f))
    ]
    if not candidates:
        raise FileNotFoundError(f"No IMU CSV files found in {imu_dir}")

    for name in candidates:
        if os.path.splitext(name)[0] == gait_name:
            return os.path.join(imu_dir, name)

    raise FileNotFoundError(f"No IMU CSV matches gait file {gait_name}")


def load_data(gait_csv, imu_csv):
    gait = pd.read_csv(gait_csv)
    imu = pd.read_csv(imu_csv)

    gait_start_ms = gait["timestamp_ns"].iloc[0]  / 1e6
    gait_end_ms   = gait["timestamp_ns"].iloc[-1] / 1e6

    imu = imu[(imu["timestamp_ms"] >= gait_start_ms) &
              (imu["timestamp_ms"] <= gait_end_ms)].copy()
    imu["t_s"] = (imu["timestamp_ms"] - gait_start_ms) / 1000.0
    gait["t_s"] = (gait["timestamp_ns"] / 1e6 - gait_start_ms) / 1000.0

    return gait, imu

def find_foot_strikes(gait):
    """Return dict of leg → list of t_s values where swing ends (1→0 transition)."""
    strikes = {leg: [] for leg in LEGS}
    for leg in LEGS:
        col = f"{leg}_in_swing"
        prev = gait[col].iloc[0]
        for _, row in gait.iterrows():
            curr = row[col]
            if prev == 1 and curr == 0:
                strikes[leg].append(row["t_s"])
            prev = curr
    return strikes

def plot(gait, imu, strikes, output_path):
    os.makedirs(os.path.dirname(output_path), exist_ok=True)

    fig, axes = plt.subplots(3, 1, figsize=(14, 9), sharex=True)
    fig.suptitle("Gait + IMU Analysis", fontsize=13, fontweight="bold")

    t   = imu["t_s"].values
    mag = np.sqrt(imu["aX_g"]**2 + imu["aY_g"]**2 + imu["aZ_g"]**2)

    # ── Panel 1: IMU magnitude + foot strikes ────────────────────────────────
    ax = axes[0]
    ax.plot(t, mag, color="black", linewidth=0.8, label="|a| (g)")
    for leg, ts_list in strikes.items():
        for ts in ts_list:
            ax.axvline(ts, color=LEG_COLORS[leg], alpha=0.6, linewidth=0.9)
    ax.set_ylabel("|acceleration| (g)")
    ax.set_title("IMU Magnitude + Foot Strikes")
    legend_patches = [mpatches.Patch(color=LEG_COLORS[l], label=l) for l in LEGS]
    ax.legend(handles=legend_patches, loc="upper right", fontsize=8, ncol=4)
    ax.grid(True, alpha=0.3)

    # ── Panel 2: Raw axes ────────────────────────────────────────────────────
    ax = axes[1]
    ax.plot(t, imu["aX_g"], label="aX", linewidth=0.7, color="tab:blue")
    ax.plot(t, imu["aY_g"], label="aY", linewidth=0.7, color="tab:orange")
    ax.plot(t, imu["aZ_g"], label="aZ", linewidth=0.7, color="tab:green")
    ax.set_ylabel("acceleration (g)")
    ax.set_title("Raw IMU Axes")
    ax.legend(loc="upper right", fontsize=8, ncol=3)
    ax.grid(True, alpha=0.3)

    # ── Panel 3: Swing phase bars ────────────────────────────────────────────
    ax = axes[2]
    y_ticks, y_labels = [], []
    for i, leg in enumerate(LEGS):
        col = f"{leg}_in_swing"
        y   = i
        gt  = gait["t_s"].values
        sw  = gait[col].values

        in_swing = False
        seg_start = None
        for j, (ts, val) in enumerate(zip(gt, sw)):
            if val == 1 and not in_swing:
                in_swing, seg_start = True, ts
            elif val == 0 and in_swing:
                ax.barh(y, ts - seg_start, left=seg_start, height=0.6,
                        color=LEG_COLORS[leg], alpha=0.8)
                in_swing = False
        if in_swing:
            ax.barh(y, gt[-1] - seg_start, left=seg_start, height=0.6,
                    color=LEG_COLORS[leg], alpha=0.8)
        y_ticks.append(y)
        y_labels.append(leg)

    ax.set_yticks(y_ticks)
    ax.set_yticklabels(y_labels)
    ax.set_xlabel("time (s)")
    ax.set_title("Swing Phase per Leg")
    ax.grid(True, alpha=0.3, axis="x")

    plt.tight_layout()
    plt.savefig(output_path, dpi=150)
    print(f"Saved {output_path}")
    plt.show()

if __name__ == "__main__":
    os.makedirs(OUTPUT_DIR, exist_ok=True)

    gait_files = [
        f
        for f in os.listdir(GAIT_DIR)
        if f.endswith(".csv") and os.path.isfile(os.path.join(GAIT_DIR, f))
    ]
    gait_files.sort()

    for gait_file in gait_files:
        gait_path = os.path.join(GAIT_DIR, gait_file)
        output_name = os.path.splitext(gait_file)[0] + "_imu.png"
        output_path = os.path.join(OUTPUT_DIR, output_name)

        imu_csv = IMU_CSV or _find_matching_imu_csv(IMU_DIR, gait_file)
        print(f"Using IMU CSV: {imu_csv}")

        gait, imu = load_data(gait_path, imu_csv)
        strikes = find_foot_strikes(gait)
        plot(gait, imu, strikes, output_path)
