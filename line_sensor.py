from machine import Pin
import time
import math

class LineReader:
    def __init__(self, pins, positions, samples=40, delay_us=15):
        self.positions = positions
        self.samples = samples
        self.pins = [Pin(i) for i in range(6)]
        self.offset = 0.0
        self.delay= delay_us
        self.darkness = 0.0
        self.confidence = 0.0
    
        
    def _reflectance_sample(self):
        # charge capacitance
        for p in self.pins:
            p.init(Pin.OUT, value=1)
        time.sleep_us(10)
        # change to input
        for p in self.pins:
            p.init(Pin.IN, pull = None)
        
        counts = [0] * len(self.pins)
        for _ in range(self.samples):
            # wait one sample period
            time.sleep_us(self.delay)
            # count the number of 1's
            for i,p in enumerate(self.pins):
                counts[i] += p.value()    
        # the pulse width is the number of 1's 
        # detected times the delay
        return [c * self.delay for c in counts]

    def _weighted_position(self, decay_times):
        min_val = min(decay_times)
        a_val = [i - min_val for i in decay_times]
        total = sum(a_val)
        if total == 0:
            return 0.0
        norm_value = [v/total for v in a_val]
        
        self.offset = 0.0
        for p,n in zip(self.positions, norm_value):
            self.offset += p * n 
        return self.offset

    def update(self): 
        self.d_times = self._reflectance_sample()

        self.offset = self._weighted_position(self.d_times)
        
        avg = sum(self.d_times)/len(self.d_times)
        self.darkness = avg 

        
        mean = avg
        variance = sum((x - mean) ** 2 for x in self.d_times) / len(self.d_times)
        alpha = 0.001
        self.confidence = 1 - math.exp(-alpha * variance)

    def read_raw(self):
        return self.d_times
