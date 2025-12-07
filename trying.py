# marathon_fixed.py
# Clean obstacle bypass: RIGHT → FORWARD → LEFT → FORWARD → SCAN → resume

from line_sensor import LineReader
from drive_control import DriveControl
from ultrasonic import Ultrasound
from machine import Pin
import time
import math

# -----------------------------
# Hardware setup
# -----------------------------
LINE_PINS = [0, 1, 2, 3, 4, 5]
LINE_POSITIONS = [-20, -12, -4, 4, 12, 20]

ULTRA_TRIGGER_PIN = 28
ULTRA_ECHO_PIN = 7

# -----------------------------
# Behavior constants
# -----------------------------
Kp = -0.32
Kd = -0.006

VEL_FAST = 20
VEL_MED  = 24
VEL_SLOW = 16

ERR_HIGH = 8
ERR_MED  = 4

STOP_DISTANCE = 25
CONFIRM_COUNT = 3
CLEAR_DISTANCE = 50
CLEAR_CONFIRM = 3

ROTATE_90_TIME = 0.90
ROTATE_SPEED_RAD = math.radians(120)

BYPASS_FORWARD_LONG_MS = 1000    #forward BEFORE the second turn
BYPASS_FORWARD_CLEAR_MS=1000 # forward AFTER turning left
BYPASS_MAX_FORWARD_MS = 1500

# Sweep-scan settings after bypass
SCAN_FORWARD_VEL = 12
SCAN_SWEEP_OMEGA = math.radians(20)
SCAN_SWEEP_PERIOD_MS = 800
SCAN_TIMEOUT_MS = 3000

# Lap detection
MIN_LAP_TIME_MS = 5000
FINISH_CONF = 0.9
FINISH_OFFSET = 3.0

MAIN_LOOP_DELAY_MS = 5

# Initialize classes
lr = LineReader(LINE_PINS, LINE_POSITIONS)
m = DriveControl()
ultra = Ultrasound(Pin(ULTRA_TRIGGER_PIN, Pin.OUT), Pin(ULTRA_ECHO_PIN, Pin.IN))

# State variables
state = "FOLLOW_LINE"
last_offset = 0.0
last_time_us = time.ticks_us()
close_count = 0
clear_count = 0
lap_start_time = time.ticks_ms()
lap_count = 0
finished = False

# New counter to distinguish first vs second obstacle
obstacle_count = 0


# -----------------------------
# Helper wrappers
# -----------------------------
def millis(): return time.ticks_ms()
def micros(): return time.ticks_us()

def sleep_ms(ms):
    start = millis()
    while time.ticks_diff(millis(), start) < ms:
        pass

# -----------------------------
# Ultrasonic checks
# -----------------------------
def check_obstacle():
    global close_count
    d = ultra.measure()
    if d != -1 and d < STOP_DISTANCE:
        close_count += 1
    else:
        close_count = 0
    return close_count >= CONFIRM_COUNT

def check_clear():
    global clear_count
    d = ultra.measure()
    if d != -1 and d >= CLEAR_DISTANCE:
        clear_count += 1
    else:
        clear_count = 0
    return clear_count >= CLEAR_CONFIRM

# -----------------------------
# Rotation function
# -----------------------------
def do_rotation(direction, degrees=90):
    """
    direction = +1 → turn right
    direction = -1 → turn left
    """
    secs = ROTATE_90_TIME * (degrees / 90.0)
    omega = direction * ROTATE_SPEED_RAD
    m.drive(0, omega)
    sleep_ms(int(secs * 1000))
    m.stop()
    sleep_ms(40)

# -----------------------------
# Raw sensor check (any black = line found)
# -----------------------------
def any_sensor_black():
    vals = lr.read_raw()
    return any(v == 0 for v in vals)

# -----------------------------
# Sweep + forward scan after bypass
# -----------------------------
def forward_scan_for_line(timeout_ms=SCAN_TIMEOUT_MS):
    """
    Slowly move forward while sweeping left-right.
    Detect line using raw sensor triggers.
    """
    start = millis()
    dir_sign = 1
    last_flip = millis()
    m.drive(SCAN_FORWARD_VEL, dir_sign * SCAN_SWEEP_OMEGA)

    while time.ticks_diff(millis(), start) < timeout_ms:
        lr.update()

        # If ANY sensor sees black, line is found
        if any_sensor_black():
            m.stop()
            return True

        # Flip the sweep direction periodically
        if time.ticks_diff(millis(), last_flip) > SCAN_SWEEP_PERIOD_MS:
            dir_sign *= -1
            last_flip = millis()
            m.drive(SCAN_FORWARD_VEL, dir_sign * SCAN_SWEEP_OMEGA)

        # Safety: check for new obstacles while scanning
        if check_obstacle():
            m.stop()
            return False

        sleep_ms(30)

    m.stop()
    return False


# ======================================================================
# MAIN LOOP
# ======================================================================
try:
    while not finished:
        sleep_ms(MAIN_LOOP_DELAY_MS)

        # -----------------------------
        # Finish line / lap detection
        # -----------------------------
        lr.update()
        if time.ticks_diff(millis(), lap_start_time) > MIN_LAP_TIME_MS:
            if lr.confidence >= FINISH_CONF and abs(lr.offset) <= FINISH_OFFSET:
                lap_count += 1
                print("Lap detected! total:", lap_count)
                finished = True
                m.stop()
                break

        # -------------------------------------------------
        # NORMAL STATE: FOLLOW THE LINE WITH PD CONTROL
        # -------------------------------------------------
        if state == "FOLLOW_LINE":

            # Detect obstacle
            if check_obstacle():
                obstacle_count += 1     # Track 1st vs 2nd obstacle
                print("Obstacle confirmed → begin bypass")
                m.stop()
                sleep_ms(80)
                state = "BYPASS_RIGHT"
                continue

            # PD correction
            lr.update()
            now = micros()
            dt = max(time.ticks_diff(now, last_time_us) / 1_000_000.0, 1e-6)
            last_time_us = now

            error = lr.offset
            d_err = (error - last_offset) / dt
            last_offset = error

            omega = Kp * error + Kd * d_err
            max_omega = math.radians(280)
            omega = max(-max_omega, min(max_omega, omega))

            ae = abs(error)
            vel = VEL_FAST if ae <= ERR_MED else (VEL_MED if ae <= ERR_HIGH else VEL_SLOW)

            m.drive(vel, omega)
            continue

        # ======================================================
        # OBSTACLE BYPASS STATE MACHINE
        # ======================================================

        # Step 1: Turn RIGHT to start the bypass
        if state == "BYPASS_RIGHT":
            do_rotation(+1, 90)
            bypass_start = millis()
            m.drive(VEL_MED, 0)
            state = "BYPASS_FORWARD1"
            continue

        # Step 2: Go forward long enough to pass the obstacle's front edge
        if state == "BYPASS_FORWARD1":
            if time.ticks_diff(millis(), bypass_start) < BYPASS_FORWARD_LONG_MS:
                m.drive(VEL_MED, 0)
                continue

            m.stop()
            sleep_ms(60)

            # Turn LEFT back toward the original line direction
            do_rotation(-1, 90)

            # Begin second forward movement
            bypass_start2 = millis()
            m.drive(VEL_MED, 0)
            state = "BYPASS_FORWARD2"
            continue

        # Step 3: Drive forward past the obstacle’s lateral body
        if state == "BYPASS_FORWARD2":
            if time.ticks_diff(millis(), bypass_start2) < BYPASS_FORWARD_CLEAR_MS:
                m.drive(VEL_MED, 0)
                continue

            m.stop()
            sleep_ms(40)

            # ------------------------------------------------------
            # ** FIXED LOGIC FOR FIRST OBSTACLE **
            # First obstacle requires ONE MORE RIGHT TURN
            # ------------------------------------------------------
            if obstacle_count == 1:
                print("First obstacle → doing extra RIGHT turn before scan")
                do_rotation(+1, 90)   # extra right turn only for obstacle #1

            # After this, attempt forward + sweeping scan
            print("Bypass complete → scanning for line")
            found = forward_scan_for_line()

            if found:
                print("Line found → resume FOLLOW_LINE")
                last_offset = lr.offset
                last_time_us = micros()
                state = "FOLLOW_LINE"
            else:
                print("Scan failed → fallback recovery")
                do_rotation(+1, 180)
                if forward_scan_for_line():
                    last_offset = lr.offset
                    last_time_us = micros()
                    state = "FOLLOW_LINE"
                else:
                    print("Could not recover → forcing resume")
                    state = "FOLLOW_LINE"

            continue

    # End LOOP

    if finished:
        print("Finished laps:", lap_count)
        m.stop()

except KeyboardInterrupt:
    m.stop()
except Exception as e:
    print("Error:", e)
    m.stop()