# 2D-Lidar-Roon-Mapper
As the time of flight sensor rotates, it gives a 2D schematic of the surrounding room within 10-15cm radius.







# lidar-2d

#include <Wire.h>
#include <VL53L0X.h>

#define STEP_PIN 25
#define DIR_PIN 26
#define EN_PIN 27

#define SDA_PIN 21
#define SCL_PIN 22

VL53L0X sensor;

const int TOTAL_STEPS = 100;
const float STEP_ANGLE = 1.8;
const int STEP_DELAY = 10000;

void stepMotor(bool direction) {

digitalWrite(DIR_PIN, direction ? HIGH : LOW);  

digitalWrite(STEP_PIN, HIGH);  
delayMicroseconds(10);  

digitalWrite(STEP_PIN, LOW);  
delayMicroseconds(STEP_DELAY);

}

void measureDistance(float angle) {

uint16_t distance = sensor.readRangeSingleMillimeters();  

if (sensor.timeoutOccurred()) {  
    distance = 0;  
}  

Serial.print(angle, 1);  
Serial.print(",");  
Serial.println(distance);

}

void setup() {

Serial.begin(115200);  

pinMode(STEP_PIN, OUTPUT);  
pinMode(DIR_PIN, OUTPUT);  
pinMode(EN_PIN, OUTPUT);  

digitalWrite(EN_PIN, LOW);  
digitalWrite(STEP_PIN, LOW);  

Wire.begin(SDA_PIN, SCL_PIN);  

sensor.setTimeout(500);  

if (!sensor.init()) {  
    Serial.println("#ERROR: SENSOR NOT DETECTED");  

    while (true) {  
        delay(1000);  
    }  
}  

sensor.setMeasurementTimingBudget(33000);  

Serial.println("#READY");  

delay(1000);

}

void loop() {

Serial.println("#SWEEP");  

// FORWARD SCAN: 0° to 180°  
for (int i = 0; i <= TOTAL_STEPS; i++) {  

    float angle = i * STEP_ANGLE;  

    measureDistance(angle);  

    if (i < TOTAL_STEPS) {  
        stepMotor(true);  
    }  
}  

delay(200);  

// RETURN: 180° to 0°  
for (int i = TOTAL_STEPS - 1; i >= 0; i--) {  

    stepMotor(false);  

    float angle = i * STEP_ANGLE;  

    measureDistance(angle);  
}  

Serial.println("#SCAN_COMPLETE");  

// Stop stepping and hold the motor at 0°  
digitalWrite(STEP_PIN, LOW);  
digitalWrite(EN_PIN, LOW);  

// Do not start another scan  
while (true) {  
    delay(1000);  
}

}









import serial
import time
import threading
import csv
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# ==========================================
# CONFIGURATION
# ==========================================

PORT = "COM6"
BAUD_RATE = 115200

CSV_FILE = "room_scan.csv"

# ==========================================
# SHARED DATA
# ==========================================

angles = []
distances = []

scan_started = False
scan_complete = False
ready = False

lock = threading.Lock()

# ==========================================
# SERIAL CONNECTION
# ==========================================

print("Connecting to ESP32...")

try:
    esp = serial.Serial(
        PORT,
        BAUD_RATE,
        timeout=0.1
    )

    # Opening serial usually resets ESP32.
    time.sleep(2)
    esp.reset_input_buffer()

    print("Connected to ESP32 on", PORT)

except Exception as e:
    print("Serial connection error:", e)
    raise SystemExit


# ==========================================
# SERIAL READING THREAD
# ==========================================

def read_serial():

    global scan_started
    global scan_complete
    global ready

    while True:

        try:
            line = esp.readline().decode(
                "utf-8",
                errors="ignore"
            ).strip()

            if not line:
                continue

            # ESP32 READY
            if line == "#READY":
                ready = True
                print("ESP32 READY")

            # SCAN START
            elif line == "#SWEEP":

                with lock:
                    angles.clear()
                    distances.clear()

                scan_started = True
                scan_complete = False

                print("Scanning started...")

            # SCAN COMPLETE
            elif line == "#SCAN_COMPLETE":

                scan_complete = True
                print("Scan completed!")

                save_data()

            # SENSOR ERROR
            elif line.startswith("#ERROR"):
                print(line)

            # ANGLE,DISTANCE DATA
            else:

                try:

                    values = line.split(",")

                    if len(values) != 2:
                        continue

                    angle = float(values[0])
                    distance = float(values[1])

                    # Ignore invalid readings
                    if distance <= 0:
                        continue

                    with lock:
                        angles.append(angle)
                        distances.append(distance)

                except ValueError:
                    continue

        except Exception as e:
            print("Serial reading error:", e)
            break


# ==========================================
# SAVE CSV DATA
# ==========================================

def save_data():

    with lock:

        saved_angles = angles.copy()
        saved_distances = distances.copy()

    with open(CSV_FILE, "w", newline="") as file:

        writer = csv.writer(file)

        writer.writerow(["Angle (degrees)", "Distance (mm)"])

        for a, d in zip(saved_angles, saved_distances):
            writer.writerow([a, d])

    print("Data saved to", CSV_FILE)


# Start serial thread
serial_thread = threading.Thread(
    target=read_serial,
    daemon=True
)

serial_thread.start()


# ==========================================
# MATPLOTLIB PLOT
# ==========================================

plt.rcParams["toolbar"] = "toolbar2"

fig, ax = plt.subplots(figsize=(12, 9))

fig.canvas.manager.set_window_title(
    "Live LiDAR Room Mapper"
)

# Maximize window where supported
try:
    fig.canvas.manager.window.state("zoomed")
except Exception:
    try:
        fig.canvas.manager.full_screen_toggle()
    except Exception:
        pass

fig.subplots_adjust(
    left=0.08,
    right=0.96,
    top=0.90,
    bottom=0.10
)

ax.set_title(
    "LIVE 2D LiDAR ROOM MAPPING",
    fontsize=18,
    fontweight="bold"
)

ax.set_xlabel("X Distance (mm)", fontsize=13)
ax.set_ylabel("Y Distance (mm)", fontsize=13)

ax.grid(True, alpha=0.35)
ax.set_aspect("equal", adjustable="box")

# Initial view
ax.set_xlim(-1000, 1000)
ax.set_ylim(0, 1000)

# Separate scatter points
scatter = ax.scatter(
    [],
    [],
    s=22,
    marker="o",
    alpha=0.85
)

status_text = ax.text(
    0.02,
    0.96,
    "Waiting for ESP32...",
    transform=ax.transAxes,
    fontsize=12,
    verticalalignment="top"
)


# ==========================================
# LIVE PLOT UPDATE
# ==========================================

def update_plot(frame):

    with lock:
        a = np.array(angles)
        d = np.array(distances)

    if len(a) == 0:
        return scatter, status_text

    # Convert degrees to radians
    radians = np.radians(a)

    # Polar to Cartesian conversion
    x = d * np.cos(radians)
    y = d * np.sin(radians)

    points = np.column_stack((x, y))

    # Update scatter plot
    scatter.set_offsets(points)

    # AUTO ZOOM
    max_distance = max(np.max(d), 100)

    view_limit = max_distance * 1.15

    ax.set_xlim(-view_limit, view_limit)
    ax.set_ylim(0, view_limit)

    # Status
    if scan_complete:
        status = (
            f"SCAN COMPLETE | "
            f"Total valid points: {len(a)}"
        )

    else:
        status = (
            f"SCANNING | "
            f"Valid points: {len(a)} | "
            f"Latest angle: {a[-1]:.1f} deg"
        )

    status_text.set_text(status)

    return scatter, status_text


# ==========================================
# START LIVE ANIMATION
# ==========================================

ani = FuncAnimation(
    fig,
    update_plot,
    interval=100,
    blit=False,
    cache_frame_data=False
)

print("Waiting for live measurements...")

plt.show()


# ==========================================
# CLEANUP
# ==========================================

try:
    if esp.is_open:
        esp.close()
except Exception:
    pass

print("Python program closed.")
