Prerequisites
-------------
- Stop any other process using the serial port (for example motor_server.py).
- Use the default port /dev/ttyTHS1 and baud 9600 unless you changed them.
- For the master server/client workflow: Jetson and PC are on the same Tailscale VPN.

Master Server/Client Architecture
---------------------------------
The Jetson runs a single master server that hosts camera streaming, snapshots,
motor control, IMU logging, and temperature logging. The user PC runs a master client that displays the
stereo preview and sends commands to the master server.

Jetson (master_server.py):
- Camera preview (JPEG stream): cam0 :9999, cam1 :9994
- Camera snapshots/recording: cam0 :9998, cam1 :9993
- Motor command socket: :9997 (w/a/d/t/q)
- Motor stream socket: :9996 (12-float angle packets)

PC (master_client.py):
- Connects to the Jetson IP, displays the stereo preview, and sends commands to the respective port.


How To Run (Master Server/Client)
---------------------------------
1) On the Jetson (server):
	cd master
	python3 master_server.py

2) On the PC (client):
	- Edit JETSON_IP in master_client.py.
	- Run:
	  python3 master_client.py

Client hotkeys:
- w: start walk
- a: turn left
- d: turn right
- s: save snapshot on Jetson
- r: record last N frames from both cameras
- x: shutdown server
- q: quit client

Note:
- When the server spawns, read_temp.py is ran right away to begin logging the stereo camera sensor data.
- When walking is initiated by 'w', the IMU logger is ran to record the stereo camera IMU data.
- From the recordings, you can run [master/clip_converter.py](master/clip_converter.py) after to either conver the last 2 recordings to clips, or give it the folder names of the recordings you want to convert

Defaults:
- Temperature data: [master/temps](master/temps)
- IMU data: [master/imu_data](master/imu_data)
- Gait data: [master/gait](master/gait)
- Snapshots: [master/images/png](master/images/png/)
- Recording frames: [master/images/recordings](master/images/recordings)
- Converted Clips: [master/output](master/output)

Motor Calibration
--------------------------------------------------------
Scripts in motor_calibration help generate per-leg gait CSVs
by measuring offsets with the Hiwonder Bus Servo app and applying them to a baseline CSV.

Main flow:
1) Turn on the Jetson and ensure VPN connection and correct wiring to the micro controller
2) Turn on a power supply or connect a battery to the rest of the bot
3) cd into /cyberus/motor_calibration and run interactive_calibration.py
4) Follow the prompted steps by the script. It was read current servo positions, show the target calibration image, and prompt for PWM offsets.
5) Check the ./new-calibrated-csvs to see the per leg calibrated CSVs
6) At this point its a good idea to check each csv file at 0%, 50%, 75%, and 100% in the gait cycle to see if the corresponding motor positions match the expected cycle positions
7) Optionally run gait csv simplifier to reduce points in the csv
8) Move the csv's into [master/csv_cut](master/csv_cut)

These csv's represent the respective gait cycles a leg will follow during walking.
Each csv can be reduced using the file simplify_gait_csv.py with a tolerance value.
The tolerance value is how close or far you will be from the original CSV file. 
	Smaller values represent closer match to the original file meaning more csv lines
	Larger values represent further match to the original file meaning less csv lines

Through testing, a tolerance value of 0.7 seemed to have a good balance of speed and quality of the original gait cycle

Run the calibration:
	python3 motor_calibration/interactive_calibration.py

Run simplify
	python3 simplify_gait_csv.py tol


Defaults:
- Base CSV: [motor_calibration/gait_optimization_output.csv](motor_calibration/gait_optimization_output.csv)
- Output CSVs: [motor_calibration/new-calibrated-csvs](motor_calibration/new-calibrated-csvs)
- Simplified CSVs: [motor_calibration/new-calibrated-csvs/simplified](motor_calibration/new-calibrated-csvs/simplified)
- Calibration images: [motor_calibration/calibration-images](motor_calibration/calibration-images)

Optional args:
	python3 motor_calibration/interactive_calibration.py --port /dev/ttyTHS1 --baud 9600 --output-dir motor_calibration/new-calibrated-csvs




Commands (read_cervo_pos.py)
----------------------------
Read servo positions:
	python3 read_cervo_pos.py read --ids 1 2 3
	python3 read_cervo_pos.py read --ids 2 3 5 6 8 9 11 12

#Move servos to positions (PWM units):
	python3 read_cervo_pos.py move --pairs 1:500 2:600 --duration 800

Calibrate to gait start (Percent_para == 0):
	python3 read_cervo_pos.py calibrate --ids 2 3 --duration 1000

Run one gait cycle (single leg):
	python3 read_cervo_pos.py gait --leg front_left --cycle 2 --min-step 1 --repeat 1

Run gait cycle indefinitely:
	python3 read_cervo_pos.py gait --leg front_left --cycle 2 --min-step 1 --repeat 0

Gait options:
- --cycle: total cycle time in seconds
- --min-step: minimum step time in ms
- --stride: use every Nth CSV row
- --repeat: number of cycles (0 = infinite)

Process for running motors
--------------------------
1) Calibrate a leg to gait start:
	 python3 read_cervo_pos.py calibrate --ids 2 3 --duration 1000

2) (Optional) Simplify the gait CSV if the cycle is too slow:
	 python3 simplify_gait_csv.py 0.7

3) Run the gait cycle:
	 python3 read_cervo_pos.py gait --leg back_left front_left --cycle 2 --min-step 1 --repeat 2
	 python3 read_cervo_pos.py gait --leg back_right front_right --cycle 2 --min-step 1 --repeat 2