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
    5600,   # Station 1
    5000,   # Station 2
    6800,   # Station 3
    6500    # Station 4
]

# Time driving back from each station
RETURN_TIMES = [
    4999,   # Return from Station 1
    5200,   # Return from Station 2
    6500,   # Return from Station 3
    5800    # Return from Station 4
]

# ============================
# STATE MACHINE VARIABLES
# ============================
station_count = 0
TOTAL_STATIONS = 4

phase = "GOING"     # GOING or RETURNING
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
        # HARD-CODED PATH FOR STATION 2
        # ==========================
        if station_count == 1:   # second station
            m.stop()

            # -----------------------------------------
            # 1) Go straight for X ms
            # -----------------------------------------
            m.drive(19, 0)
            time.sleep_ms(2100)    # <-- adjust S2_STRAIGHT
            m.stop()

            # -----------------------------------------
            # 2) Turn left/right for Y ms
            # -----------------------------------------
            m.drive(0, math.radians(200))       # <-- turn left (adjust if needed)
            time.sleep_ms(500)     # <-- adjust S2_TURN
            m.stop()

            # -----------------------------------------
            # 3) Go forward into station 2
            # -----------------------------------------
            m.drive(20, 0)
            time.sleep_ms(1200)    # <-- adjust S2_FORWARD

            # We have REACHED the station → go to PAUSE
            m.stop()
            state = "PAUSE"
            state_entry_time = time.ticks_ms()
            continue   # IMPORTANT: skip the PD logic below

        error = lr.offset
        if abs(error) > 8.0:
            velocity = 10
        elif abs(error) > 4.0:
            velocity = 12
        else:
            velocity = 15

        derivative = (error - last_offset) / dt_s if dt_s > 0 else 0
        last_offset = error

        angular_velocity = Kp * error + Kd * derivative
        m.drive(velocity, angular_velocity)

        # Use station-specific time
        if time.ticks_diff(time.ticks_ms(), state_entry_time) > CENTER_TIMES[station_count]:
            m.stop()
            state = "PAUSE"
            state_entry_time = time.ticks_ms()


    # =========================================================
    #                        PAUSE
    #           (Arrived at the station)
    # =========================================================
    elif state == "PAUSE":
        m.stop()

        # LED ON (arrival)
        np[0] = (0, 255, 0)
        np[1] = (0, 255, 0)
        np.write()
        time.sleep(0.5)

        # Blink red
        np[0] = (255, 0, 0)
        np[1] = (255, 0, 0)
        np.write()
        time.sleep(0.3)
        np.fill((0,0,0)); np.write()
        time.sleep(0.3)

        if time.ticks_diff(time.ticks_ms(), state_entry_time) > 1500:
            state = "TURN180"
            state_entry_time = time.ticks_ms()


    # =========================================================
    #                       TURN 180
    # =========================================================
    elif state == "TURN180":
        if station_count == 0:
            m.drive(0, -math.radians(360))
        if station_count == 1:
            m.drive(0, -math.radians(350))
        if station_count == 2:
            m.drive(0, -math.radians(360))

        if time.ticks_diff(time.ticks_ms(), state_entry_time) > 1800:
            m.stop()
            station_count += 1
            phase = "RETURNING"
            state = "REFOLLOW"
            state_entry_time = time.ticks_ms()


    # =========================================================
    #                       REFOLLOW
    #           (Returning to start OR going next)
    # =========================================================
    elif state == "REFOLLOW":

        if station_count == 2:   # second station
            m.stop()

            # -----------------------------------------
            # 1) Go straight for X ms
            # -----------------------------------------
            m.drive(19, 0)
            time.sleep_ms(1300)    # <-- adjust S2_STRAIGHT
            m.stop()

            # -----------------------------------------
            # 2) Turn left/right for Y ms
            # -----------------------------------------
            m.drive(0, -math.radians(195))       # <-- turn left (adjust if needed)
            time.sleep_ms(500)     # <-- adjust S2_TURN
            m.stop()

            # -----------------------------------------
            # 3) Go forward into station 2
            # -----------------------------------------
            m.drive(18, 0)
            time.sleep_ms(900)    # <-- adjust S2_FORWARD

            m.drive(0, -math.radians(150))
            time.sleep_ms(499) 

            m.drive(18,0)
            time.sleep_ms(2600)

            # We have REACHED the station → go to PAUSE
            m.stop()
            state = "PAUSE2"
            state_entry_time = time.ticks_ms()
            continue   # IMPORTANT: skip the PD logic below
            
        else:    
            error = lr.offset
            if abs(error) > 8.0:
                velocity1 = 12
            elif abs(error) > 4.0:
                velocity1 = 14
            else:
                velocity1 = 17

            derivative = (error - last_offset) / dt_s if dt_s > 0 else 0
            last_offset = error
            angular_velocity = Kp * error + Kd * derivative

            m.drive(velocity1, angular_velocity)

        # Use RETURN_TIMES
        if time.ticks_diff(time.ticks_ms(), state_entry_time) > RETURN_TIMES[station_count - 1]:
            m.stop()

            if phase == "RETURNING":
                # back at start
                if station_count < TOTAL_STATIONS:
                    state = "PAUSE2"
                else:
                    state = "STOP"
            state_entry_time = time.ticks_ms()


    # =========================================================
    #                       PAUSE2
    #              (Back at starting point)
    # =========================================================
    elif state == "PAUSE2":
        m.stop()

        # LED ON (back home)
        np[0] = (0, 255, 0)
        np[1] = (0, 255, 0)
        np.write()
        time.sleep(0.5)

        # blink red
        np.fill((255, 0, 0))
        np.write()
        time.sleep(0.3)
        np.fill((0,0,0))
        np.write()
        time.sleep(0.3)

        if time.ticks_diff(time.ticks_ms(), state_entry_time) > 1500:
            if station_count == 1:
                phase = "GOING"
                state = "CENTER"
            else:
                phase = "GOING"
                state = "TURN_LEFT"
            state_entry_time = time.ticks_ms()


    # =========================================================
    #                      TURN LEFT
    #          (Face the next station branch)
    # =========================================================
    elif state == "TURN_LEFT":
        m.drive(0, math.radians(120))
        time.sleep_ms(100)

        if time.ticks_diff(time.ticks_ms(), state_entry_time) > 1900:
            m.stop()
            phase = "GOING"
            state = "CENTER"
            state_entry_time = time.ticks_ms()


    # =========================================================
    #  STOP (All stations visited)
    # =========================================================
    elif state == "STOP":
        m.stop()
        np.fill((255, 0, 0))  # final red
        np.write()
        while True:
            m.stop()