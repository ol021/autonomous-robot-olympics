from line_sensor import LineReader
from drive_control import DriveControl
from ultrasonic import Ultrasound
from machine import Pin
import time
import math

# ------------------------------
# INIT
# ------------------------------
obstacle_count = 0
pins = [0,1,2,3,4,5]
positions = [-20,-12,-4,4,12,20]
lr = LineReader(pins, positions)
m = DriveControl()

trigger = Pin(28, Pin.OUT)
echo    = Pin(7, Pin.IN)
ultra   = Ultrasound(trigger, echo)

Kp = -0.32
Kd = -0.006
SCAN_TIMEOUT = 2500

scan_start = None
scan_direction = 1

STOP_DISTANCE = 24
CONFIRM = 5.0

state = "FOLLOW_LINE"
close_count = 0
last_offset = 0
last_time_us = time.ticks_us()


# ------------------------------
# Timing helper
# ------------------------------
def wait_ms(ms):
    start = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), start) < ms:
        pass


# ------------------------------
# MAIN LOOP
# ------------------------------
while True:

    # ---------------------------
    # FOLLOW_LINE with obstacle detection
    # ---------------------------
    if state == "FOLLOW_LINE":
        # ultrasonic check
        d = ultra.measure()
        if d != -1 and d < STOP_DISTANCE -  2:
            close_count += 1
        else:
            close_count = max(close_count - 0.5, 0) 

        if close_count >= CONFIRM:
            m.stop()
            state = "STOP"
            stop_start = time.ticks_ms()
            close_count = 0
            continue

        # PD line following
        lr.update()
        current = time.ticks_us()
        dt = max(time.ticks_diff(current, last_time_us) / 1_000_000, 1e-6)
        last_time_us = current
        error = lr.offset
        d = (error - last_offset) / dt
        last_offset = error
        omega = Kp * error + Kd * d

        # speed based on error
        if abs(error) > 8:
            vel = 18
        elif abs(error) > 4:
            vel = 22
        else:
            vel = 25

        m.drive(vel, omega)
        continue

    # ---------------------------
    # STOP STATE
    # ---------------------------
    if state == "STOP":
        if time.ticks_diff(time.ticks_ms(), stop_start) > 400:
            obstacle_count += 1
            if obstacle_count == 1:
                state = "TURN_LEFT"
            else:
                state = "TURN_RIGHT"
            turn_start = time.ticks_ms()
        continue

    # ---------------------------
    # TURN_LEFT
    # ---------------------------
    if state == "TURN_LEFT":
        fwd_start = time.ticks_ms()
        m.drive(0, -math.radians(140))  # rotate left
        # rotate for fixed time or until orientation roughly away from obstacle
        if time.ticks_diff(time.ticks_ms(), turn_start) > 1000:
            if obstacle_count == 1:
                state =  "FORWARD_PAST_OBSTACLE"
            else:
                state = "FORWARD_E_AFTER_LEFT"
            #fwd_start = time.ticks_ms()
        continue

    # ---------------------------
    # FORWARD_PAST_OBSTACLE
    # ---------------------------
    if state == "FORWARD_PAST_OBSTACLE":
        m.drive(20, 0)  # forward
        # keep moving until obstacle cleared
        d = ultra.measure()
        if time.ticks_diff(time.ticks_ms(), fwd_start) > 900:
            state = "TURN_RIGHT"
            turn_start = time.ticks_ms()
        continue

    if state == "FORWARD_E_PAST_OBSTACLE":
        m.drive(20, 0)  # forward
        # keep moving until obstacle cleared
        time.sleep_ms(800)
        d = ultra.measure()
        if time.ticks_diff(time.ticks_ms(), fwd_start) > 900:
            state = "TURN_LEFT"
            turn_start = time.ticks_ms()
        continue
    
    # ---------------------------
    # TURN_RIGHT (back toward line)
    # ---------------------------
    if state == "TURN_RIGHT":
        fwd_start = time.ticks_ms()
        m.drive(0, math.radians(140))  # rotate right
        if time.ticks_diff(time.ticks_ms(), turn_start) > 1000:
            if obstacle_count == 1:
                state = "FORWARD_AFTER_LEFT"
            else:
                state =  "FORWARD_E_PAST_OBSTACLE"
            #fwd_start = time.ticks_ms()
        continue

    # ---------------------------
    # FORWARD_AFTER_LEFT
    # ---------------------------
    if state == "FORWARD_AFTER_LEFT":
        lr.update()
        omega = -0.4  # small left-right sweep
        m.drive(18, omega)
        time.sleep_ms(850)

        if time.ticks_diff(time.ticks_ms(), fwd_start) > 900:
            state = "SCAN_FOR_LINE"
            scan_start = None
            fwd_start = None
        continue

    
    if state == "FORWARD_E_AFTER_LEFT":
        lr.update()
        omega = -0.3  # small left-right sweep
        m.drive(18, omega)
        time.sleep_ms(850)

        if time.ticks_diff(time.ticks_ms(), fwd_start) > 900:
            state = "SCAN_E_FOR_LINE"
            scan_start = None
            fwd_start = None
        continue
        

    # ---------------------------
    # SCAN_FOR_LINE
    # ---------------------------
    if state == "SCAN_FOR_LINE":
        if scan_start is None:
            scan_start = time.ticks_ms()
            scan_direction = -1  # start rotating clockwise

        lr.update()
        omeg = 1.3 * scan_direction
        m.drive(10, omeg)

        if lr.confidence > 0.6:
            state = "FOLLOW_LINE"
            last_offset = lr.offset
            last_time_us = time.ticks_us()
            scan_start = None
        else:
            if time.ticks_diff(time.ticks_ms(), scan_start) > SCAN_TIMEOUT:
                scan_direction *= -1  # reverse rotation
                scan_start = time.ticks_ms()


    if state == "SCAN_E_FOR_LINE":
        if scan_start is None:
            scan_start = time.ticks_ms()
            scan_direction2 = -1  # start rotating clockwise

        lr.update()
        omeg = 1.1 * scan_direction2
        m.drive(10, omeg)

        if lr.confidence > 0.7:
            state = "FOLLOW_LINE"
            last_offset = lr.offset
            last_time_us = time.ticks_us()
            scan_start = None
        else:
            if time.ticks_diff(time.ticks_ms(), scan_start) > SCAN_TIMEOUT:
                scan_direction2 *= -1  # reverse rotation
                scan_start = time.ticks_ms()