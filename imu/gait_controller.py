import subprocess
import signal
import os
import sys
import tty
import termios

IMU_LOGGER_PATH = "/home/cyberus/dylan/imu_logger"
MODE_FILE = "/home/cyberus/dylan/current_mode.txt"

def get_key():
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        return sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)

def write_mode(mode):
    with open(MODE_FILE, 'w') as f:
        f.write(mode)

imu_process = None

print("Gait Controller Ready")
print("W = start walking | Q = stop")
print()

try:
    while True:
        key = get_key()

        if key == 'w' and imu_process is None:
            write_mode("walking")
            imu_process = subprocess.Popen([IMU_LOGGER_PATH], stdout=subprocess.DEVNULL)
            print("Walking started — IMU logging...")

        elif key == 'q' and imu_process is not None:
            write_mode("stopped")
            imu_process.send_signal(signal.SIGINT)
            imu_process.wait()
            imu_process = None
            print("Stopped — CSV saved.")

        elif key == '\x03':  # Ctrl+C
            break

finally:
    if imu_process is not None:
        imu_process.send_signal(signal.SIGINT)
        imu_process.wait()
    if os.path.exists(MODE_FILE):
        os.remove(MODE_FILE)