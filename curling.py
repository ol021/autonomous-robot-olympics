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

# LEDs
np = neopixel.NeoPixel(Pin(18), 8)
def set_led(color):
    for i in range(8):
        np[i] = color
    np.write()

# --- PD gains ---
Kp = -0.32
Kd = -0.006
last_offset = 0.0
last_time_us = time.ticks_us() - 10000

# --- Distance settings ---
TARGET = 45     # cm
THRESHOLD = 1
LED_DIST = 90
VELOCITY_MIN = 20
VELOCITY_MAX = 30


distance_travelled = 0.0  # in cm
TARGET_DIST = 300
last_time_s = time.time()

# --- Last heading used when line is lost ---
last_angular_velocity = 0

try:
    while True:
        # --- Ultrasound distance check ---
        distance = us.measure()
        if distance == -1:
            m.stop()
            continue


         # --- PD Line Following or Straight ---
        lr.update()
        current_time_us = time.ticks_us()
        dt_s = time.ticks_diff(current_time_us, last_time_us) / 1_000_000
        last_time_us = current_time_us

        if lr.confidence > 0.2:
            error = lr.offset
            derivative = (error - last_offset) / dt_s if dt_s > 0 else 0
            angular_velocity = (Kp * error) + (Kd * derivative)
            last_offset = error

                # Forward speed
            if lr.confidence > 0.3:
                if abs(error) > 8.0:
                    velocity = 22
                elif abs(error) > 4.0:
                    velocity = 24
                else:
                    velocity = 27
        else:
            angular_velocity = 0  # go straight if line lost
            derivative = 0
            error = 0
            last_offset = 0        
            if angular_velocity != 0:
                angular_velocity = 0
            angular_velocity = -0.05    
            velocity = 15

        # Clamp velocity
        velocity = min(VELOCITY_MAX, max(VELOCITY_MIN, velocity))

        # --- Update estimated distance ---
        # distance = speed * time; velocity is in cm/s
        distance_travelled += velocity * dt_s
        

        # Stop after reaching approx. 2.25 m
        if distance_travelled >= 300:
            set_led((0, 255, 0))
        if distance_travelled >= TARGET_DIST:
            m.stop()
            #print(velocity)
            #print(f"Target distance reached: {distance_travelled:.1f} cm")
              # light LEDs once
            break

        # Drive
        m.drive(velocity, angular_velocity)
        time.sleep_ms(1)

finally:
    m.stop()