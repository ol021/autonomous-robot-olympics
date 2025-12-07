# marathon_bypass_right_first.py
# Marathon robot: follow line, detect obstacle, bypass by:
#   1) TURN RIGHT
#   2) FORWARD (fixed / until clear)
#   3) TURN LEFT (back toward original heading)
#   4) FORWARD while scanning for the line -> reacquire -> FOLLOW_LINE

from line_sensor import LineReader
from drive_control import DriveControl
from ultrasonic import Ultrasound
from machine import Pin
import time
import math

# -----------------------------
# Hardware setup (edit if needed)
# -----------------------------
LINE_PINS = [0, 1, 2, 3, 4, 5]
LINE_POSITIONS = [-20, -12, -4, 4, 12, 20]
ULTRA_TRIGGER_PIN = 28
ULTRA_ECHO_PIN = 7

# -----------------------------
# Tunable behavior constants
# -----------------------------
Kp = -0.42
Kd = -0.008

VEL_FAST = 28
VEL_MED  = 22
VEL_SLOW = 16

ERR_HIGH = 8
ERR_MED  = 4

STOP_DISTANCE = 25        # cm -> obstacle detection
CONFIRM_COUNT = 3

CLEAR_DISTANCE = 40       # cm -> considered cleared when ultrasonic >= this
CLEAR_CONFIRM = 2

# Rotation timing: tune so that ROTATE_90_TIME approximates 90°
ROTATE_90_TIME = 0.9
ROTATE_SPEED_RAD = math.radians(120)

# Bypass parameters (right-first bypass)
BYPASS_TURN_DEG = 90          # degrees to turn right initially
BYPASS_FORWARD_MS = 900
BYPASS_BACK_TURN_DEG = 95

# Safety / retries
BYPASS_MAX_FORWARD_MS = 3500  # max forward allowed during bypass
SCAN_TIMEOUT_MS = 2200

# Scanning while moving forward to find line
SCAN_CONF_THRESHOLD = 0.55
SCAN_FORWARD_VEL = 12

MIN_LAP_TIME_MS = 5000
FINISH_CONF = 0.9
FINISH_OFFSET = 3.0

MAIN_LOOP_DELAY_MS = 5

# -----------------------------
# Initialize modules
# -----------------------------
lr = LineReader(LINE_PINS, LINE_POSITIONS)
m = DriveControl()

trigger = Pin(ULTRA_TRIGGER_PIN, Pin.OUT)
echo = Pin(ULTRA_ECHO_PIN, Pin.IN)
ultra = Ultrasound(trigger, echo)

# -----------------------------
# State machine variables
# -----------------------------
state = "FOLLOW_LINE"
close_count = 0
clear_count = 0

last_offset = 0.0
last_time_us = time.ticks_us()

lap_start_time = time.ticks_ms()
lap_count = 0
finished = False

# timing helpers for bypass states
bypass_start_ms = None

# -----------------------------
# Helpers
# -----------------------------
def millis():
    return time.ticks_ms()

def micros():
    return time.ticks_us()

def sleep_ms(ms):
    start = millis()
    while time.ticks_diff(millis(), start) < ms:
        pass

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

def do_rotation(direction, degrees=90):
    secs = ROTATE_90_TIME * (degrees / 90.0)
    omega = direction * ROTATE_SPEED_RAD
    m.drive(0, omega)
    sleep_ms(int(secs * 1000))
    m.stop()
    sleep_ms(50)   # small settle

# -----------------------------
# Main loop
# -----------------------------
try:
    while not finished:
        sleep_ms(MAIN_LOOP_DELAY_MS)

        # lap detection
        lr.update()
        if time.ticks_diff(millis(), lap_start_time) > MIN_LAP_TIME_MS:
            if lr.confidence >= FINISH_CONF and abs(lr.offset) <= FINISH_OFFSET:
                lap_count += 1
                lap_start_time = millis()
                print("Lap detected! total:", lap_count)
                finished = True
                m.stop()
                break

        # FSM
        if state == "FOLLOW_LINE":
            # check obstacle
            if check_obstacle():
                print("Obstacle confirmed -> STOP then bypass (right-first)")
                m.stop()
                sleep_ms(100)
                state = "TURN_RIGHT_FOR_BYPASS"
                continue

            # PD follow
            lr.update()
            current_us = micros()
            dt = max(time.ticks_diff(current_us, last_time_us) / 1_000_000.0, 1e-6)
            last_time_us = current_us
            error = lr.offset
            d_err = (error - last_offset) / dt
            last_offset = error
            omega = Kp * error + Kd * d_err
            max_omega = math.radians(280)
            omega = max(-max_omega, min(max_omega, omega))

            ae = abs(error)
            if ae > ERR_HIGH:
                vel = VEL_SLOW
            elif ae > ERR_MED:
                vel = VEL_MED
            else:
                vel = VEL_FAST

            m.drive(vel, omega)
            continue

        # ----- TURN RIGHT FIRST -----
        if state == "TURN_RIGHT_FOR_BYPASS":
            print("Turning right", BYPASS_TURN_DEG, "deg")
            do_rotation(direction=1, degrees=BYPASS_TURN_DEG)
            # after turning right, start forward pass
            m.drive(VEL_MED, 0)
            bypass_start_ms = millis()
            state = "BYPASS_FORWARD"
            continue

        # ----- FORWARD PAST OBSTACLE (fixed forward, monitor clearance) -----
        if state == "BYPASS_FORWARD":
            elapsed = time.ticks_diff(millis(), bypass_start_ms)
            # keep driving forward for at least BYPASS_FORWARD_MS
            if elapsed < BYPASS_FORWARD_MS:
                m.drive(VEL_MED, 0)
                continue

            # If ultrasonic says cleared, stop forward and prepare to turn left
            if check_clear():
                print("Clear after forward segment -> TURN LEFT to re-orient")
                m.stop()
                sleep_ms(80)
                state = "TURN_LEFT_REORIENT"
                continue

            # safety timeout
            if elapsed > BYPASS_MAX_FORWARD_MS:
                print("Bypass forward timeout, attempting reorient anyway")
                m.stop()
                sleep_ms(80)
                state = "TURN_LEFT_REORIENT"
                continue

            # otherwise continue forward
            m.drive(VEL_MED, 0)
            continue

        # ----- TURN LEFT to face original heading -----
        if state == "TURN_LEFT_REORIENT":
            print("Turning left", BYPASS_BACK_TURN_DEG, "deg")
            do_rotation(direction=-1, degrees=BYPASS_BACK_TURN_DEG)
            sleep_ms(60)
            # after turning left, start scanning forward for the line (move forward slowly while scanning)
            m.drive(SCAN_FORWARD_VEL, 0)
            scan_start = millis()
            state = "FORWARD_SCAN_FOR_LINE"
            continue

        # ----- FORWARD while scanning for the line -----
        if state == "FORWARD_SCAN_FOR_LINE":
            lr.update()
            # if line confidence high enough -> reacquire
            if lr.confidence >= SCAN_CONF_THRESHOLD:
                print("Line found during forward-scan -> rejoin line")
                m.stop()
                sleep_ms(50)
                last_offset = lr.offset
                last_time_us = micros()
                state = "FOLLOW_LINE"
                continue

            # also check safety clear (if obstacle still too close, stop)
            if check_obstacle():
                print("Obstacle reappeared during forward-scan: STOP and retry")
                m.stop()
                sleep_ms(100)
                # fallback: do a small left rotation to try to move further around
                do_rotation(direction=-1, degrees=40)
                # then continue forward scan
                m.drive(SCAN_FORWARD_VEL, 0)
                bypass_start_ms = millis()   # reset bypass timer to avoid immediate timeout
                continue

            # timeout and safety: if scanning too long without finding line, try a sweep
            if time.ticks_diff(millis(), scan_start) > SCAN_TIMEOUT_MS:
                print("Forward-scan timeout: stop and perform small in-place scan")
                m.stop()
                # do a small in-place sweep (left then right) to try to catch the line
                do_rotation(direction=-1, degrees=45)   # left small
                lr.update()
                if lr.confidence >= SCAN_CONF_THRESHOLD:
                    m.stop()
                    last_offset = lr.offset
                    last_time_us = micros()
                    state = "FOLLOW_LINE"
                    continue
                do_rotation(direction=1, degrees=90)    # right larger sweep
                lr.update()
                if lr.confidence >= SCAN_CONF_THRESHOLD:
                    m.stop()
                    last_offset = lr.offset
                    last_time_us = micros()
                    state = "FOLLOW_LINE"
                    continue
                # if still not found, back up slightly and try forward-scan again
                print("Still not found, backup and try forward-scan again")
                m.drive(-VEL_MED, 0)
                sleep_ms(150)
                m.stop()
                m.drive(SCAN_FORWARD_VEL, 0)
                scan_start = millis()
            # keep driving forward while scanning
            m.drive(SCAN_FORWARD_VEL, 0)
            continue

    # end main while

    if finished:
        print("Finished lap(s):", lap_count)
        m.stop()

except KeyboardInterrupt:
    print("Interrupted; stopping.")
    m.stop()
except Exception as e:
    print("Error:", e)
    m.stop()