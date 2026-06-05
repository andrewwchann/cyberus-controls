import os
import pandas as pd
import matplotlib.pyplot as plt

# Edit these values to select which temps CSV to plot
# TEMPS_FILE = "temps_1778634757.csv"  # name only, from this temps folder
OUTPUT = "./temps_graph.png"

BUS_COLORS = {"bus9_temp_c": "tab:blue", "bus10_temp_c": "tab:orange"}

def load_data(temps_file):
    # temps_dir = os.path.dirname(os.path.abspath(__file__))
    # temps_path = os.path.join(temps_dir, temps_file)
    data = pd.read_csv(temps_file)
    data["timestamp"] = pd.to_datetime(
        data["timestamp(jetson time)"], format="%H:%M:%S", errors="coerce"
    )
    return data

def plot(data):
    fig, ax = plt.subplots(figsize=(12, 5))
    ax.plot(
        data["timestamp"],
        data["bus9_temp_c"],
        label="bus9_temp_c",
        color=BUS_COLORS["bus9_temp_c"],
        linewidth=1.2,
    )
    ax.plot(
        data["timestamp"],
        data["bus10_temp_c"],
        label="bus10_temp_c",
        color=BUS_COLORS["bus10_temp_c"],
        linewidth=1.2,
    )
    ax.set_title("Bus Temperatures")
    ax.set_xlabel("timestamp")
    ax.set_ylabel("temperature (C)")
    ax.legend(loc="upper right")
    ax.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig(OUTPUT, dpi=150)
    print(f"Saved {OUTPUT}")
    # plt.show()
