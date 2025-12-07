import machine
import time
import random

# Ultrasonic Sensor Class 
class Ultrasound:
    def __init__(self, trigger, echo, timeout=1000*1000):
        self.t = trigger
        self.e = echo
        self.timeout = timeout

    def measure(self):
        self.t.low()
        time.sleep_us(2)
        self.t.high()
        time.sleep_us(15)
        self.t.low()

        start = time.ticks_us()
        while self.e.value() == 0:
            if time.ticks_diff(time.ticks_us(), start) > self.timeout:
                return -1
            signaloff = time.ticks_us()

        start = time.ticks_us()
        while self.e.value() == 1:
            if time.ticks_diff(time.ticks_us(), start) > self.timeout:
                return -1
            signalon = time.ticks_us()

        timepassed = signalon - signaloff
        Distance = (timepassed / 2) / 29.1  # cm
        return Distance


# Helper Functions 
REST = 0  # used to indicate a rest note

def distance_to_pitch_factor(distance):
    """Adjust the pitch of sound based on the distance from an obstacle."""
    if distance <= 0:
        return 1.0
    if distance < 10:
        return 0.6
    elif distance < 20:
        return 0.8
    elif distance < 40:
        return 0.9
    elif distance < 80:
        return 1.0
    else:
        return 1.1

def play_tone(speaker, freq, duration):
    """Play a tone on the speaker."""
    if freq == REST:
        speaker.duty_u16(0)
    else:
        speaker.freq(int(freq))
        speaker.duty_u16(32768)
    time.sleep(duration)
    speaker.duty_u16(0)

def festive_light_show(pixels, color):
    """Make the NeoPixels shimmer or pulse for each note."""
    for i in range(len(pixels)):
        # Slight flicker with varying brightness
        r, g, b = color
        brightness = random.uniform(0.3, 1.0)
        pixels[i] = (int(r * brightness), int(g * brightness), int(b * brightness))
    pixels.write()
