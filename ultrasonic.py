from machine import Pin, PWM
import neopixel
import time

class Ultrasound():
    def __init__(self, trigger, echo, timeout=1000*1000):
        self.t = trigger
        self.e = echo
        self.timeout = timeout
    def measure(self):
	 # create trigger pulse
        self.t.low()
        time.sleep_us(2)
        self.t.high()
        time.sleep_us(15)
        self.t.low()
	 # wait for start of echo
        start = time.ticks_us()
        while self.e.value() == 0:
            if time.ticks_diff(time.ticks_us(), start) > self.timeout:
                return -1
        signaloff = time.ticks_us()
	 # measure echo width
        start = time.ticks_us()
        while self.e.value() == 1:
            if time.ticks_diff(time.ticks_us(), start) > self.timeout:
                return -1
        signalon = time.ticks_us()
        # compute width
        timepassed = signalon - signaloff
        # return distance in cm
        Distance = (timepassed / 1000) * 17.4 + 3.28
        return Distance # Replace with your calculated values!

# --- Initialize Ultrasonic Sensor ---
trigger = Pin(5, Pin.OUT)
echo = Pin(4, Pin.IN)
ultra = Ultrasound(trigger, echo)

# --- Initialize Speaker ---
speaker = PWM(Pin(15))  # Buzzer on GP15
speaker.duty_u16(0)     # off initially

# --- Initialize NeoPixel Strip ---
GP_NUM = 28
NUM_PIXELS = 8
pixels = neopixel.NeoPixel(Pin(GP_NUM), NUM_PIXELS)

def set_pixels(color):
    """Fill NeoPixel strip with given RGB color"""
    pixels.fill(color)
    pixels.write()

def distance_to_color(distance):
    """Map distance (cm) to color"""
    if distance < 10:
        return (255, 0, 0)   # red
    elif distance < 20:
        return (255, 50, 0)  # orange
    elif distance < 40:
        return (255, 255, 0) # yellow
    elif distance < 80:
        return (0, 255, 0)   # green
    else:
        return (0, 0, 255)   # blue (far away)

if __name__ == "__main__":
    
    while True:
        distance = ultra.measure()
        if distance == -1:
            print("Timeout error")
            speaker.duty_u16(0)
            set_pixels((0, 0, 255))  # blue = error
            time.sleep(0.5)
            continue

        print(f"Distance: {distance:.2f} cm")

        # Set color based on distance
        color = distance_to_color(distance)
        set_pixels(color)

        # Adjust beep speed based on distance
        if distance < 10:
            delay = 0.05
        elif distance < 20:
            delay = 0.1
        elif distance < 40:
            delay = 0.2
        elif distance < 80:
            delay = 0.4
        else:
            delay = 0.8

        # Play beep (tone frequency can also depend on distance)
        freq = int(500 + (2000 / max(distance, 1)))  # higher pitch when closer
        speaker.freq(freq)
        speaker.duty_u16(30000)  # sound on
        time.sleep(0.05)
        speaker.duty_u16(0)      # sound off

        time.sleep(delay)