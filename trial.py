from line_sensor import LineReader
from drive_control import DriveControl
from ultrasonic import Ultrasound
from machine import Pin
import time
import math
import neopixel

# ---------- Setup ----------
pins = [0,1,2,3,4,5]
positions = [-20, -12, -4, 4, 12, 20]
lr = LineReader(pins=pins, positions=positions)
m = DriveControl()

trigger = Pin(28, Pin.OUT)
echo = Pin(7, Pin.IN)
ultra = Ultrasound(trigger, echo)

np = neopixel.NeoPixel(Pin(18), 8)

# PD control
Kp = -0.32
Kd = -0.006

last_offset = 0.0
last_time_us = time.ticks_us()

state = "FOLLOW_TO_ST1"
state_entry_time = time.ticks_ms()

DISTANCE_STOP_CM = 12

# --- Timing constants ---
TURN180_TIME_MS = 1400
RETURN_TIME_MS  = 4500     # working center stop

# Station 2 hardcoding:
TURN_LEFT_TIME_MS     = 950   # turn from center to grey line
GREY_DRIVE_TIME_MS    = 1800  # follow grey line duration
ALIGN_BLACK_TIME_MS    = 600  # small turn to drop onto black
DRIVE_BLACK_TIME_MS    = 1800 # follow black toward station 2
ULTRA_ENABLE_DELAY_MS  = 400  # ignore ultrasonic initially

# ---------- LED Blink ----------
def blink_arrival():
    np[0] = (0,255,0)
    np[1] = (0,255,0)
    np.write()
    time.sleep(0.3)
    np[0] = (255,0,0)
    np[1] = (255,0,0)
    np.write()
    time.sleep(0.2)
    np[0] = (0,0,0)
    np[1] = (0,0,0)
    np.write()

# ---------------------------
#         MAIN LOOP
# ---------------------------
while True:

    current_us = time.ticks_us()
    dt_s = time.ticks_diff(current_us, last_time_us) / 1_000_000
    last_time_us = current_us

    lr.update()
    distance = ultra.measure()

    # ============================================================
    #                    STATION 1 (WORKING)
    # ============================================================
    if state == "FOLLOW_TO_ST1":
        error = lr.offset
        velocity = 15
        derivative = (error - last_offset)/dt_s if dt_s else 0
        last_offset = error
        angular = Kp*error + Kd*derivative
        m.drive(velocity, angular)

        if 0 < distance < DISTANCE_STOP_CM:
            m.stop()
            state = "PAUSE_AT_ST1"
            state_entry_time = time.ticks_ms()

    elif state == "PAUSE_AT_ST1":
        m.stop()
        blink_arrival()
        if time.ticks_diff(time.ticks_ms(), state_entry_time) > 500:
            state = "TURN_180"
            state_entry_time = time.ticks_ms()

    elif state == "TURN_180":
        m.drive(0, -math.radians(260))
        if time.ticks_diff(time.ticks_ms(), state_entry_time) > TURN180_TIME_MS:
            m.stop()
            state = "RETURN_HOME"
            state_entry_time = time.ticks_ms()

    elif state == "RETURN_HOME":
        error = lr.offset
        velocity = 14
        derivative = (error - last_offset)/dt_s if dt_s else 0
        last_offset = error
        angular = Kp*error + Kd*derivative
        m.drive(velocity, angular)

        if time.ticks_diff(time.ticks_ms(), state_entry_time) > RETURN_TIME_MS:
            m.stop()
            state = "PAUSE_BEFORE_ST2"
            state_entry_time = time.ticks_ms()

    elif state == "PAUSE_BEFORE_ST2":
        m.stop()
        blink_arrival()
        if time.ticks_diff(time.ticks_ms(), state_entry_time) > 500:
            state = "TURN_LEFT_TO_GREY"
            state_entry_time = time.ticks_ms()

    # ============================================================
    #                    STATION 2 (HARDCODED)
    # ============================================================

    elif state == "TURN_LEFT_TO_GREY":
        m.drive(0, -math.radians(200))   # gentle left turn
        if time.ticks_diff(time.ticks_ms(), state_entry_time) > TURN_LEFT_TIME_MS:
            m.stop()
            state = "DRIVE_GREY"
            state_entry_time = time.ticks_ms()

    elif state == "DRIVE_GREY":
        # follow grey using PD (ignore color)
        error = lr.offset
        velocity = 16
        derivative = (error - last_offset)/dt_s if dt_s else 0
        last_offset = error
        angular = Kp*error + Kd*derivative
        m.drive(velocity, angular)

        if time.ticks_diff(time.ticks_ms(), state_entry_time) > GREY_DRIVE_TIME_MS:
            m.stop()
            state = "ALIGN_TO_BLACK"
            state_entry_time = time.ticks_ms()

    elif state == "ALIGN_TO_BLACK":
        m.drive(0, math.radians(150))  # small right turn onto black line
        if time.ticks_diff(time.ticks_ms(), state_entry_time) > ALIGN_BLACK_TIME_MS:
            m.stop()
            state = "FOLLOW_BLACK_TO_ST2"
            state_entry_time = time.ticks_ms()

    elif state == "FOLLOW_BLACK_TO_ST2":
        # follow black path using PD
        error = lr.offset
        velocity = 14
        derivative = (error - last_offset)/dt_s if dt_s else 0
        last_offset = error
        angular = Kp*error + Kd*derivative
        m.drive(velocity, angular)

        # follow black line for fixed time
        if time.ticks_diff(time.ticks_ms(), state_entry_time) > DRIVE_BLACK_TIME_MS:
            state = "CHECK_FOR_ST2"
            state_entry_time = time.ticks_ms()

    elif state == "CHECK_FOR_ST2":
        # NOW ultrasonic is allowed
        m.drive(10, 0)

        # only stop when truly near station 2
        if 0 < distance < DISTANCE_STOP_CM:
            m.stop()
            state = "PAUSE_AT_ST2"
            state_entry_time = time.ticks_ms()

    elif state == "PAUSE_AT_ST2":
        m.stop()
        blink_arrival()
        # STOP HERE FOR NOW (no return logic yet)
        state = "STOP"

    elif state == "STOP":
        m.stop()
        np[0] = (255,0,0)
        np[1] = (255,0,0)
        np.write()
        while True:
            m.stop()

    time.sleep(0.005)


