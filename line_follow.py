from line_sensor import LineReader
from drive_control import DriveControl
import time

# 1. --- Setup ---
# Instantiate your classes
pins = [0,1,2,3,4,5]
positions = [-20, -12, -4, 4, 12, 20]
lr = LineReader(pins=pins, positions=positions)
m = DriveControl() # you might have different constructor values


# Set a base speed. 30 is a good start.
velocity = 20
last_offset = 0.0
last_time_us = time.ticks_us() - 10000 # Initialize in the past

Kp = -0.32    # Proportional gain
Kd = -0.006 # Derivative gain (start with a small value!)

# 2. --- Control Loop ---
try:
     while True:
        # --- PD Control Logic ---
        
        # Calculate dt (time delta)
        current_time_us = time.ticks_us()
        dt_us = time.ticks_diff(current_time_us, last_time_us)
        dt_s = dt_us / 1000000.0 # convert to seconds
        last_time_us = current_time_us

        # Get sensor reading
        lr.update()
        
        # P-term
        error = lr.offset
        
        # D-term
        # Note: We must check dt_s to avoid ZeroDivisionError
        # This also handles the first loop
        derivative = 0
        if dt_s > 0:
            derivative = (error - last_offset) / dt_s
        
        # PD Calculation
        angular_velocity = (Kp * error) + (Kd * derivative)
        
        # Save current error for next loop
        last_offset = error
        

        # --- END CONTROL LOGIC ---
        

        # Send the command to the motors
        # Note: We use -angular_velocity if your motor
        # class defines a positive angle as a left turn.
        # This depends on your motor.drive() implementation.
        # Let's start by assuming a positive value turns right.
       
        print(lr.confidence)
               
        # A small delay is not needed if your loop
        # is fast, but 1ms can be okay. (try differnt values!)
        time.sleep_ms(1)

        if abs(error) > 8.0:
            velocity = 19
        elif abs(error) > 4.0:
            velocity = 22
        else:
            velocity = 25
        
        m.drive(velocity, angular_velocity)
        

finally:
    m.stop() # Always stop the motors