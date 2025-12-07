from drive_control import DriveControl
from sound import play_tone, REST
import machine, neopixel, time, math, random

# === NOTE FREQUENCIES ===
C4, D4, E4, F4, G4, A4, B4, C5 = 262, 294, 330, 349, 392, 440, 494, 523

# === Accurate Jingle Bells melody ===
JINGLE_BELLS = [
    # "We wish you a Merry Christmas"
    (C4, 0.25), (F4, 0.25), (F4, 0.25), (G4, 0.25),
    (F4, 0.25), (E4, 0.5),

    # "We wish you a Merry Christmas"
    (C4, 0.25), (F4, 0.25), (F4, 0.25), (G4, 0.25),
    (F4, 0.25), (E4, 0.5),

    # "We wish you a Merry Christmas"
    (C4, 0.25), (C5, 0.25), (A4, 0.25), (A4, 0.25),
    (G4, 0.25), (F4, 0.5),

    # "And a Happy New Year!"
    (G4, 0.25), (G4, 0.25), (A4, 0.25), (G4, 0.25),
    (F4, 0.25), (E4, 0.25), (D4, 0.25), (D4, 0.25), (C4, 0.75)
]


CHRISTMAS_COLORS = [(255, 0, 0), (0, 255, 0), (255, 255, 255)]  # red, green, white


class Robot:
    def __init__(self):
        self.drive = DriveControl()
        self.speaker = machine.PWM(machine.Pin(22))
        self.speaker.duty_u16(0)
        self.pixels = neopixel.NeoPixel(machine.Pin(18), 8)

    def lights(self):
        """Cycle festive colors randomly."""
        color = random.choice(CHRISTMAS_COLORS)
        for i in range(8):
            self.pixels[i] = color
        self.pixels.write()

    def move_sequence(self, step):
        """Structured choreography by step number."""
        if step == 0:
            self.drive.drive(15, 0)  # strong forward
        elif step == 1:
            self.drive.drive(15, 0)  # keep moving forward
        elif step == 2:
            self.drive.drive(-15, 0)  # move backward
        elif step == 3:
            self.drive.drive(-15, 0)  # continue backward
        elif step == 4:
            self.drive.drive(9, math.radians(180))  # right spin
        elif step == 5:
            self.drive.drive(9, -math.radians(180))  # left spin
        elif step == 6:
            self.drive.drive(9, math.radians(60))  # arc right
        elif step == 7:
            self.drive.drive(9, -math.radians(60))  # arc left
        elif step == 8:
            self.drive.drive(12, 0)  # gentle forward again
        elif step == 9:
            self.drive.drive(-12, 0)  # gentle backward retreat
        elif step == 10:
            self.drive.drive(0, math.radians(360))  # celebration spin
        else:
            self.drive.stop()

    def run(self):
        print("[Robot] Starting JingleBot Dance!")
        self.lights()
        play_tone(self.speaker, C5, 0.5)
        
        start_time = time.time()
        total_time = 27  # ~28 seconds total
        note_index = 0
        move_step = 0
        move_timer = time.time()

        MOVE_TIMES = [3, 3, 2, 2, 2, 2, 3, 3, 2, 2, 4]  # duration per move
        MOVE_END = [sum(MOVE_TIMES[:i+1]) for i in range(len(MOVE_TIMES))]

        while time.time() - start_time < total_time:
            elapsed = time.time() - start_time

            # 1. Melody
            freq, dur = JINGLE_BELLS[note_index]
            play_tone(self.speaker, freq, dur * 0.9)
            note_index = (note_index + 1) % len(JINGLE_BELLS)

            # 2. Light show
            self.lights()

            # 3. Movement choreography (timed)
            if move_step < len(MOVE_END) and elapsed >= MOVE_END[move_step]:
                move_step += 1
            self.move_sequence(move_step)

        # --- Finale: stop & sparkle ---
        self.drive.stop()
        self.speaker.duty_u16(0)
        for _ in range(10):
            self.lights()
            time.sleep(0.1)

        # now turn all LEDs OFF
        for i in range(8):
            self.pixels[i] = (0, 0, 0)
        self.pixels.write()

        print(f"[Robot] Routine finished ({time.time() - start_time:.1f}s)!")



# === MAIN ENTRY POINT ===
if __name__ == "__main__":
    robot = Robot()
    time.sleep(1)  # short setup delay
    robot.run()