from line_sensor import LineReader
from drive_control import DriveControl
import machine, time

class Ultrasound:
    def __init__(self, trigger, echo, timeout=50000):
        self.trigger = trigger
        self.echo = echo
        self.timeout = timeout

    def measure(self):
        # Trigger 10µs pulse
        self.trigger.low()
        time.sleep_us(2)
        self.trigger.high()
        time.sleep_us(10)
        self.trigger.low()

        # Wait for echo HIGH
        start = time.ticks_us()
        while self.echo.value() == 0:
            if time.ticks_diff(time.ticks_us(), start) > self.timeout:
                return -1

        signaloff = time.ticks_us()   # echo start

        # Wait for echo LOW
        while self.echo.value() == 1:
            if time.ticks_diff(time.ticks_us(), signaloff) > self.timeout:
                return -1

        signalon = time.ticks_us()    # echo end

        # pulse width
        duration = time.ticks_diff(signalon, signaloff)

        # convert to distance
        distance_cm = duration * 0.01715
        return distance_cm if distance_cm > 0 else -1

def get_distance():
    d = ultra.measure()
    return 999 if d == -1 else d


# ================================
#  ROBOT INIT
# ================================
pins = [0,1,2,3,4,5]
positions = [-20, -12, -4, 4, 12, 20]
lr = LineReader(pins=pins, positions=positions)

m = DriveControl()

trigger = machine.Pin(28, machine.Pin.OUT)
echo = machine.Pin(7, machine.Pin.IN)
ultra = Ultrasound(trigger, echo)


# ================================
#  WAIT FOR START GATE
# ================================
print("Waiting for start gate...")

GATE_NEAR = 12     # gate right in front of robot
GATE_UP   = 18     # gate raised (distance increases)

# → Wait until gate is close
print(get_distance())
while get_distance() > GATE_NEAR:
    m.stop()
    time.sleep_ms(15)

print("Gate detected. Waiting for lift...")

# Wait until gate lifts
print(get_distance())
while get_distance() < GATE_UP:
    m.stop()
    time.sleep_ms(10)

print("Gate lifted — GO!")
print(get_distance())
time.sleep_ms(60)     # small debounce


Kp = -0.25
Kd = -0.017

velocity = 20
last_offset = 0.0
last_time_us = time.ticks_us()

FINISH_DISTANCE_CM = 10
BLACK_LINE_THRESHOLD = 0.60


# ================================
#  MAIN RACE LOOP
# ================================
try:
    while True:

        # --- dt computation ---
        now = time.ticks_us()
        dt_s = time.ticks_diff(now, last_time_us) / 1_000_000.0
        last_time_us = now

        # --- Read line sensors ---
        lr.update()
        error = lr.offset

        # Derivative
        de = 0 if dt_s <= 0 else (error - last_offset) / dt_s
        last_offset = error

        # PD control
        angular = (Kp * error) + (Kd * de)

        # Speed scheduling
        if abs(error) > 8.0:
            velocity = 19
        elif abs(error) > 4.0:
            velocity = 22
        else:
            velocity = 25

        # Drive
        m.drive(velocity, angular)

        # Read distance (for safety & finish)
        d = get_distance()

        # Stop conditions
        if d < FINISH_DISTANCE_CM:
            print("Stopping — wall detected!")
            break

        if lr.confidence > BLACK_LINE_THRESHOLD:
            print("Stopping — black finish line detected!")
            break

        time.sleep_ms(1)

finally:
    m.stop()
    print("Race complete.")
