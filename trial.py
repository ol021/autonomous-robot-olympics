from line_sensor import LineReader
from drive_control import DriveControl
from ultrasonic import Ultrasound
from machine import Pin
import time
import math
import neopixel

# ============================
#       SETUP
# ============================
pins = [0,1,2,3,4,5]
positions = [-20, -12, -4, 4, 12, 20]
lr = LineReader(pins=pins, positions=positions)
m = DriveControl()

trigger = Pin(28, Pin.OUT)
echo = Pin(7, Pin.IN)
ultra = Ultrasound(trigger, echo)

np = neopixel.NeoPixel(Pin(18), 8)

# ============================
# PD Control
# ============================
Kp = -0.32
Kd = -0.006
last_offset = 0.0
last_time_us = time.ticks_us()

# ============================
# TIMING ARRAYS
# ============================
# Time driving forward to each station
CENTER_TIMES = [
    5000,   # Station 1
    5000,   # Station 2
    7000,   # Station 3
    6500    # Station 4
]

# Time driving back from each station
RETURN_TIMES = [
    4999,   # Return from Station 1
    5200,   # Return from Station 2
    6000,   # Return from Station 3
    5800    # Return from Station 4
]

# ============================
# TURNING TABLE (based on map)
# ============================
# After returning to center, turn to face next station
# (station_count AFTER increment)
# Station 1 done → turn to Station 2 → LEFT 90°
# Station 2 done → turn to Station 3 → LEFT 180°
# Station 3 done → turn to Station 4 → RIGHT 90°
TURN_DIRECTIONS = [
    ("left", 90),    # After Station 1  ➜ face west (Station 2)
    ("left", 180),   # After Station 2  ➜ face south (Station 3)
    ("right", 90)    # After Station 3  ➜ face east (Station 4)
]

# Turn speeds (tune only if needed)
TURN_SPEED = math.radians(180)  # angular velocity
TURN_TIME_PER_DEG = 8           # ms per degree

# ============================
# STATE MACHINE VARIABLES
# ============================
station_count = 0
TOTAL_STATIONS = 4

phase = "GOING"     # GOING / RETURNING
state = "CENTER"
state_entry_time = time.ticks_ms()

# ============================
#       MAIN LOOP
# ============================
while True:

    # Timing update
    current_us = time.ticks_us()
    dt_s = time.ticks_diff(current_us, last_time_us) / 1_000_000
    last_time_us = current_us

    lr.update()

    # =========================================================
    #                        CENTER
    # =========================================================
    if state == "CENTER":

        # ==========================
        # SPECIAL LOGIC: STATION 2
        # ==========================
        if station_count == 1:   # second station
            m.stop()

            # 1) Straight
            m.drive(20, 0)
            time.sleep_ms(1997)
            m.stop()

            # 2) Turn to branch
            m.drive(0, math.radians(200))
            time.sleep_ms(500)
            m.stop()

            # 3) Forward into station 2
            m.drive(20, 0)
            time.sleep_ms(1600)

            m.stop()
            state = "PAUSE"
            state_entry_time = time.ticks_ms()
            continue

        # Normal PD line-following
        error = lr.offset
        velocity = 13 if abs(error) > 5 else 17

        derivative = (error - last_offset) / dt_s if dt_s > 0 else 0
        last_offset = error

        angular_velocity = Kp * error + Kd * derivative
        m.drive(velocity, angular_velocity)

        # Stop for station arrival
        if time.ticks_diff(time.ticks_ms(), state_entry_time) > CENTER_TIMES[station_count]:
            m.stop()
            state = "PAUSE"
            state_entry_time = time.ticks_ms()

    # =========================================================
    #                        PAUSE
    # =========================================================
    elif state == "PAUSE":
        m.stop()

        np[0] = (0,255,0); np[1] = (0,255,0); np.write()
        time.sleep(0.5)

        np[0]=(255,0,0); np[1]=(255,0,0); np.write()
        time.sleep(0.3)
        np.fill((0,0,0)); np.write()
        time.sleep(0.3)

        if time.ticks_diff(time.ticks_ms(), state_entry_time) > 1500:
            state = "TURN180"
            state_entry_time = time.ticks_ms()

    # =========================================================
    #                       TURN 180° (returning)
    # =========================================================
    elif state == "TURN180":

        # You can tune each station's 180 turn as before
        if station_count == 0:
            m.drive(0, -math.radians(360))
        elif station_count == 1:
            m.drive(0, -math.radians(350))
        else:
            m.drive(0, -math.radians(360))

        if time.ticks_diff(time.ticks_ms(), state_entry_time) > 1800:
            m.stop()
            station_count += 1       # <-- NOW we increment
            phase = "RETURNING"
            state = "REFOLLOW"
            state_entry_time = time.ticks_ms()

    # =========================================================
    #                       REFOLLOW (return trip)
    # =========================================================
    elif state == "REFOLLOW":

        # SPECIAL LOGIC: RETURNING FROM STATION 2
        if station_count == 2:
            m.stop()

            # Straight out of station 2
            m.drive(20,0)
            time.sleep_ms(1400)
            m.stop()

            # Turn back to main line
            m.drive(0, math.radians(200))
            time.sleep_ms(500)
            m.stop()

            # Forward to center line
            m.drive(20,0)
            time.sleep_ms(1997)
            m.stop()

            state = "PAUSE2"
            state_entry_time = time.ticks_ms()
            continue

        # Normal PD line following
        error = lr.offset
        velocity1 = 13 if abs(error) > 5 else 17

        derivative = (error - last_offset) / dt_s if dt_s > 0 else 0
        last_offset = error
        angular_velocity = Kp * error + Kd * derivative

        m.drive(velocity1, angular_velocity)

        # Check if we finished return trip
        if time.ticks_diff(time.ticks_ms(), state_entry_time) > RETURN_TIMES[station_count - 1]:
            m.stop()
            state = "PAUSE2"
            state_entry_time = time.ticks_ms()

    # =========================================================
    #                   PAUSE2 (back at center)
    # =========================================================
    elif state == "PAUSE2":
        m.stop()

        np[0]=(0,255,0); np[1]=(0,255,0); np.write()
        time.sleep(0.5)

        np.fill((255,0,0)); np.write()
        time.sleep(0.3)
        np.fill((0,0,0)); np.write()
        time.sleep(0.3)

        if time.ticks_diff(time.ticks_ms(), state_entry_time) > 1500:

            # If all stations done → STOP
            if station_count >= TOTAL_STATIONS:
                state = "STOP"
            else:
                # Go to navigation turn to face next station
                state = "TURN_NAV"

            state_entry_time = time.ticks_ms()

    # =========================================================
    #           TURN_NAV (navigate to next station)
    # =========================================================
    elif state == "TURN_NAV":

        # Choose correct turn based on completed stations
        direction, angle_deg = TURN_DIRECTIONS[station_count - 1]
        duration_ms = angle_deg * TURN_TIME_PER_DEG

        if direction == "left":
            m.drive(0, TURN_SPEED)
        else:
            m.drive(0, -TURN_SPEED)

        if time.ticks_diff(time.ticks_ms(), state_entry_time) >= duration_ms:
            m.stop()
            phase = "GOING"
            state = "CENTER"
            state_entry_time = time.ticks_ms()

    # =========================================================
    #                        STOP
    # =========================================================
    elif state == "STOP":
        m.stop()
        np.fill((255,0,0)); np.write()
        while True:
            m.stop()
