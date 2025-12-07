# drive_control.py: This module controls the robot's motor system and provides functions to move forward, backward, turn, and stop.

import machine
import math
import time

class DriveControl:
    def __init__(self):
        # Initialize motor control pins
        self.M1A = machine.PWM(machine.Pin(8))
        self.M1B = machine.PWM(machine.Pin(9))
        self.M2A = machine.PWM(machine.Pin(10))
        self.M2B = machine.PWM(machine.Pin(11))

        # Set PWM frequency and default duty cycle
        for m in [self.M1A, self.M1B, self.M2A, self.M2B]:
            m.freq(8000)
            m.duty_u16(0)

        # Robot physical constants
        self.L = 13.0         # Wheelbase (cm)
        self.K_DUTY = 1192    # Conversion factor cm/s → PWM duty

        # Separate biases
        self.FWD_BIAS = -0.22   # works for forward
        self.REV_BIAS = -0.04   # adjust separately for reverse

        # Straight-line PID to fix drift
        self.straight_integral = 0
        self.prev_straight_error = 0
        self.Kp_straight = 0.04
        self.Ki_straight = 0.000
        self.Kd_straight = 0.001

    def _set_motor(self, pwm_fwd, pwm_rev, duty):
        """Set motor direction and speed based on duty value."""
        MIN_DUTY = 9000  # minimum torque duty

        if duty > 0:
            duty = max(duty, MIN_DUTY)
            pwm_fwd.duty_u16(int(duty))
            pwm_rev.duty_u16(0)

        elif duty < 0:
            duty = min(duty, -MIN_DUTY)
            pwm_fwd.duty_u16(0)
            pwm_rev.duty_u16(int(-duty))

        else:
            pwm_fwd.duty_u16(0)
            pwm_rev.duty_u16(0)
            
    def drive(self, v_robot, omega):
        """
        Drive robot with given linear (v_robot) and angular (omega) velocity.
        Positive omega = turn right, negative omega = turn left.
        """
         # --------------------------
        # 1. Auto straight-line correction
        # --------------------------
        if abs(omega) < 0.0001:  # you WANT to go straight
            # drift estimate (difference between motor duties)
            # positive = robot drifting LEFT
            drift_error = 0  # <-- placeholder (improve with gyro if available)

            # Simple PD drift correction based on motor duty difference
            # Estimate left drift = right motor slightly weaker
            drift_error = (self.FWD_BIAS)  

            d_error = drift_error - self.prev_straight_error
            self.prev_straight_error = drift_error

            correction = (self.Kp_straight * drift_error
                        + self.Kd_straight * d_error)

            # this creates a slight omega to counter drift
            omega = correction
        # --------------------------

        # Choose bias depending on direction
        bias = self.FWD_BIAS if v_robot >= 0 else self.REV_BIAS
        left_bias = 1.0 - bias / 2
        right_bias = 1.0 + bias / 2

        v_right = v_robot - (self.L / 2.0) * omega
        v_left  = v_robot + (self.L / 2.0) * omega

        duty_right = v_right * self.K_DUTY * right_bias
        duty_left  = v_left  * self.K_DUTY * left_bias

        self._set_motor(self.M1A, self.M1B, duty_left)
        self._set_motor(self.M2A, self.M2B, duty_right)

        

    def stop(self):
        """Stop both motors immediately."""
        for m in [self.M1A, self.M1B, self.M2A, self.M2B]:
            m.duty_u16(0)
        print("[Drive] Motors stopped.")