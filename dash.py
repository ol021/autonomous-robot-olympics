from machine import Pin, PWM
import neopixel, time
from line_sensor import LineReader
from drive_control import DriveControl
from ultrasonic import Ultrasound

# --- Setup ---
m = DriveControl()

# Line sensors
pins = [0, 1, 2, 3, 4, 5]
positions = [-20, -12, -4, 4, 12, 20]
lr = LineReader(pins, positions)

# Ultrasonic
trigger = Pin(28, Pin.OUT)
echo    = Pin(7, Pin.IN)
us      = Ultrasound(trigger, echo)

np = neopixel.NeoPixel(Pin(18), 8)
def set_led(color):
    for i in range(8):
        np[i] = color
    np.write()


# --- PD gains ---
velocity = 32
Kp = -0.32
Kd = -0.006
last_offset = 0.0
last_time_us = time.ticks_us() - 10000

# --- Distance settings ---
TARGET = 45     # cm
THRESHOLD = 1
LED_DIST = 90
VELOCITY_MIN = 15
VELOCITY_MAX = 32

FINISH_LINE_CONFIDENCE = 0.95 # strong black line at end
FINISH_OFFSET_TOLERANCE = 6      # must be centered!

# --- Wait for barrier ---
BARRIER_DIST = 10  # cm threshold for barrier removal
print("Waiting for barrier to be removed...")
while True:
    distance = us.measure()
    if distance == -1:
        continue
    if distance > BARRIER_DIST:
        break
    time.sleep_ms(50)

print("Barrier removed! Starting movement.")
FINISH_IGNORE_TIME_MS = 6500
start_time = time.ticks_ms()  

# === 3. MAIN RACE LOOP ===
FINISH_DISTANCE_CM = 8        # wall at end of track
BLACK_LINE_THRESHOLD = 0.95  # confidence threshold to detect finish line
object_detected = 10
try:
    while True:
         # --- PD Line Following or Straight ---
        lr.update()

        # === Detect finish line (BIG black strip) ===
        if time.ticks_diff(time.ticks_ms(), start_time) > FINISH_IGNORE_TIME_MS:
            d = us.measure()
            if d != -1 and d <= object_detected:
                print("Wall detected STOP")
                m.stop()
                set_led((0,255,0))
                break

        current_time_us = time.ticks_us()
        dt_s = time.ticks_diff(current_time_us, last_time_us) / 1_000_000
        last_time_us = current_time_us

        if lr.confidence < 0.3:
            angular_velocity = 0
            last_offset = 0.0
            derivative = 0.0
            velocity = 32
        else:
            error = lr.offset
            derivative = (error - last_offset) / dt_s if dt_s > 0 else 0
            angular_velocity = (Kp * error) + (Kd * derivative)
            last_offset = error
            
            if abs(error) > 8.0:
                velocity = 24
            elif abs(error) > 4.0:
                velocity = 28
            else:
                velocity = 32

        # === Send drive command ===
        m.drive(velocity, angular_velocity)

finally:
    m.stop()
    print("Race complete.")


