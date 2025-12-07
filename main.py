from line_sensor import LineReader
import time

pins = [0,1,2,3,4,5]
positions = [-20, -12, -4, 4, 12, 20]
lr = LineReader(pins=pins, positions=positions)
while True:
    lr.update()
    print(f"Offset: {lr.offset:6.2f} mm | Darkness: {lr.darkness:6.1f} | Confidence: {lr.confidence:4.2f}")
    time.sleep(0.1)
