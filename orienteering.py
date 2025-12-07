from line_sensor import LineReader
from drive_control import DriveControl
from ultrasonic import Ultrasound
from machine import Pin
import time
import neopixel

# ---------------- Setup ----------------
pins = [0, 1, 2, 3, 4, 5]
positions = [-20, -12, -4, 4, 12, 20]
lr = LineReader(pins=pins, positions=positions)
m = DriveControl()

trigger = Pin(28, Pin.OUT)
echo = Pin(7, Pin.IN)
ultra = Ultrasound(trigger, echo)

np = neopixel.NeoPixel(Pin(18), 8)

# ---------------- PID Parameters ----------------
Kp = -0.32
Kd = -0.006
last_offset = 0.0
last_time_us = time.ticks_us() - 10000

# ---------------- Settings ----------------
velocity_forward = 20
stop_distance = 10  # cm from object to stop
backup_time = 1.0  # seconds to back up
turn_180_time = 2.3  # Time for 180° turn

# Station navigation angles (from center):
# 1: Forward-left (-30°), 2: Left (-90°), 3: Behind-left (-135°), 4: Right (90°)
station_angles = [-30, -90, -135, 90]
station_drive_times = [2.0, 1.5, 2.0, 1.5]  # seconds to drive to each station

# ---------------- States ----------------
state = "GO_TO_STATION"
state_entry_time = time.ticks_ms()

# ---------------- Station Tracking ----------------
current_station = 1  # Start with station 1
total_stations = 4
at_center = True  # Start at center

# For detecting intersection (center)
intersection_count = 0
last_line_detection = time.ticks_ms()

while True:
    now_us = time.ticks_us()
    dt_us = time.ticks_diff(now_us, last_time_us)
    dt = max(dt_us / 1_000_000, 0.001)
    last_time_us = now_us

    distance = ultra.measure()
    lr.update()

    # ================= GO_TO_STATION STATE =================
    if state == "GO_TO_STATION":
        # Follow line to the station
        error = lr.offset
        derivative = (error - last_offset) / dt
        last_offset = error

        ang = Kp * error + Kd * derivative
        m.drive(velocity_forward, ang)

        # Detect object (station)
        if distance != -1 and distance < stop_distance:
            m.stop()
            state = "AT_STATION"
            state_entry_time = time.ticks_ms()
            print(f"Arrived at Station {current_station}")

    # ================= AT_STATION STATE =================
    elif state == "AT_STATION":
        m.stop()
        
        # Flash station-specific color
        colors = [(255,0,0), (0,255,0), (0,0,255), (255,255,0)]
        color = colors[current_station-1]
        
        for _ in range(3):
            np[0] = color
            np[1] = color
            np.write()
            time.sleep(0.5)
            np[0] = (0,0,0)
            np[1] = (0,0,0)
            np.write()
            time.sleep(0.2)
        
        print(f"Station {current_station} done.")
        
        # Check if all stations visited
        if current_station >= total_stations:
            state = "DONE"
        else:
            state = "RETURN_TO_CENTER"
            state_entry_time = time.ticks_ms()

    # ================= RETURN_TO_CENTER STATE =================
    elif state == "RETURN_TO_CENTER":
        # 1. Backup from object
        m.drive(-15, 0)
        if time.ticks_diff(time.ticks_ms(), state_entry_time) > backup_time * 1000:
            m.stop()
            time.sleep(0.3)
            
            # 2. Turn 180° to face back toward center
            state = "TURN_TO_CENTER"
            state_entry_time = time.ticks_ms()
            print("Backed up, turning to center...")

    # ================= TURN_TO_CENTER STATE =================
    elif state == "TURN_TO_CENTER":
        # Turn 180° to face center
        m.drive(0, 40)
        
        if time.ticks_diff(time.ticks_ms(), state_entry_time) > turn_180_time * 1000:
            m.stop()
            
            # Now follow line back to center
            state = "FOLLOW_TO_CENTER"
            state_entry_time = time.ticks_ms()
            last_offset = 0
            print("Turned, following line to center...")

    # ================= FOLLOW_TO_CENTER STATE =================
    elif state == "FOLLOW_TO_CENTER":
        # Follow line until we reach center (intersection)
        error = lr.offset
        derivative = (error - last_offset) / dt
        last_offset = error

        ang = Kp * error + Kd * derivative
        m.drive(velocity_forward, ang)
        
        # Detect intersection (center)
        # When most sensors see line = intersection
        raw_values = lr.read_raw()
        if raw_values:
            line_count = sum(1 for v in raw_values if v > 500)
            if line_count >= 4:  # At least 4 sensors see line
                m.stop()
                state = "AT_CENTER"
                state_entry_time = time.ticks_ms()
                print("Reached center!")

    # ================= AT_CENTER STATE =================
    elif state == "AT_CENTER":
        m.stop()
        
        # Flash center indicator (white)
        np[0] = (255, 255, 255)
        np[1] = (255, 255, 255)
        np.write()
        time.sleep(1)
        np[0] = (0, 0, 0)
        np[1] = (0, 0, 0)
        np.write()
        
        # Move to next station
        current_station += 1
        
        # Turn to face next station
        state = "TURN_TO_NEXT_STATION"
        state_entry_time = time.ticks_ms()
        print(f"Turning toward Station {current_station}...")

    # ================= TURN_TO_NEXT_STATION STATE =================
    elif state == "TURN_TO_NEXT_STATION":
        # Get angle for next station
        angle = station_angles[current_station-1]
        
        # Convert angle to turn direction
        # Positive = right, Negative = left
        turn_direction = 40 if angle > 0 else -40
        
        m.drive(0, turn_direction)
        
        # Turn duration based on angle (90° = 1 sec, 180° = 2 sec, etc.)
        turn_time = abs(angle) / 90.0  # 90° per second
        
        if time.ticks_diff(time.ticks_ms(), state_entry_time) > turn_time * 1000:
            m.stop()
            
            # Drive forward to the station
            state = "DRIVE_TO_STATION"
            state_entry_time = time.ticks_ms()
            drive_time = station_drive_times[current_station-1]
            print(f"Driving to Station {current_station} for {drive_time} seconds...")

    # ================= DRIVE_TO_STATION STATE =================
    elif state == "DRIVE_TO_STATION":
        # Drive straight toward station
        m.drive(15, 0)  # Slow speed
        
        drive_time = station_drive_times[current_station-1]
        if time.ticks_diff(time.ticks_ms(), state_entry_time) > drive_time * 1000:
            m.stop()
            
            # Now follow line to station (if needed) or go straight to detection
            state = "GO_TO_STATION"
            state_entry_time = time.ticks_ms()
            print(f"Near Station {current_station}, looking for object...")

    # ================= DONE STATE =================
    elif state == "DONE":
        m.stop()
        # Celebration pattern
        for _ in range(5):
            for i in range(8):
                np[i] = (0, 255, 0)
            np.write()
            time.sleep(0.3)
            for i in range(8):
                np[i] = (0, 0, 0)
            np.write()
            time.sleep(0.3)
        print("ALL STATIONS VISITED! MISSION COMPLETE!")
        while True:
            time.sleep(1)

    else:
        m.stop()
        print("Unknown state!")
        while True:
            time.sleep(0.1)