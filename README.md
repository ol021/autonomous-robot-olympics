# Robot Olympics Project – ECEG 341

**Team Members:** Hasiba Hasin Royesh & Odilon Ligan 
**Course:** ECEG 341: Robot Olympics  

---

## Robot Photo
![Robot Photo](path/to/photo1.jpg)  

---

## 1. Introduction – Robot Design Overview

Our robot was built following the standard ECEG341 Open Robotic Platform (ORP) architecture, using the 160 mm dual-plate circular chassis. The design features:

- **Drive System:** Two-wheel differential drive with TT gear motors mounted on 3D-printed brackets; front and rear smooth casters for stability.  
- **Controller:** Maker Pi RP2040 mounted on the upper plate.  
- **Power:** 3.7V LiPo battery.  
- **Sensors:**  
  - Pololu QTRX 6-channel line sensor for line-following events.  
  - HC-SR04 ultrasonic distance sensor for obstacle detection in Orienteering.  

**Code Structure:**

| File | Purpose |
|------|---------|
| `drive_control.py` | Low-level motor control and speed ramping |
| `line_sensor.py` | Line sensor reading, normalization, confidence scoring |
| `line_follow.py` | General-purpose line-following routines |
| `marathon.py` | Marathon event behavior |
| `dash.py` | 1-Meter Dash behavior |
| `curling.py` | Curling event behavior |
| `breaking.py` | Stop Within Circle / performance routine |
| `orienteering.py` | Obstacle navigation using ultrasonic sensing |
| `ultrasonic.py` | Ultrasonic trigger/echo timing and distance measurement |
| `main.py` | Top-level selection of event routines |

This modular structure allowed us to test and iterate each event independently, minimizing risk of breaking other components.

---

## 2. Event Performances

### 2.1 Slalom (Line-Following Slalom)

**Approach & Code Strategy:**  
- PD line-following algorithm with weighted line center and confidence metric.  
- Proportional steering corrections and speed adjustments on curves.

**Testing:**  
- Extensive track testing. Tuned KP, KD gains, and velocity.  
- Adjusted sensor smoothing windows and confidence thresholds.

**Successes:**  
- Smooth, reliable line-following on test track.

**Frustrations & Competition Outcome:**  
- Uploaded wrong file during competition → disqualified.

**Reflection:**  
- Strong algorithm and collaboration. Testing showed robust design.

---

### 2.2 1-Meter Dash

**Approach & Code Strategy:**  
- Speed ramp function for smooth acceleration.  
- Start-gate wait with ultrasonic sensor.  
- Forward-facing distance check to stop safely at end.

**Testing:**  
- Verified lane stability and proper barrier wait.  
- Minor motor adjustments to correct drift.

**Successes:**  
- Fast, stable dash with accurate lane following.

**Frustrations:**  
- Minimal; very consistent event.

**Reflection:**  
- Reliable simple behaviors work when tuned thoroughly.

---

### 2.3 Marathon

**Approach & Code Strategy:**  
- Long-distance line-following with obstacle handling.  
- Multi-state FSM for obstacle avoidance and line reacquisition.  
- Speed adjustments based on offset magnitude.  

**Testing:**  
- Mixed performance; drift and oscillations occurred over long distances.

**Successes:**  
- Developed fallback strategies and incremental improvements.

**Frustrations & Competition Outcome:**  
- Missed lines, drifted, occasionally hit obstacles.  

**Reflection:**  
- Highlighted need for robustness over short-term accuracy.  

---

### 2.4 Breaking (Stop Within Circle)

**Approach & Code Strategy:**  
- Time-based movement choreography with music and LED lights.  
- Predefined timeline ensured completion under 30 seconds.

**Testing:**  
- Consistent stopping inside circle; refined for battery variations.

**Competition Outcome:**  
- Drifted outside arena due to floor and battery differences.

**Reflection:**  
- Open-loop timing is sensitive to physical variations; real-time feedback recommended.

---

### 2.5 Curling

**Approach & Code Strategy:**  
- PD line-following into momentum-based glide for scoring circle.  
- Motors cut when target distance reached; LEDs signal completion.

**Testing:**  
- Excellent accuracy in multiple trials.

**Competition Outcome:**  
- Only scored 2 points due to fallback angular velocity causing drift.

**Reflection:**  
- Autonomous motion is sensitive to environmental changes; fallback logic must be robust.

---

### 2.6 Orienteering

**Approach & Code Strategy:**  
- Combined PD line-following, ultrasonic checks, and timing-based navigation.  
- Hard-coded sequence for Station 2.

**Testing:**  
- Tuned travel durations and hard-coded turns.  
- Verified station arrival accuracy.

**Successes:**  
- Successfully reached 2 out of 4 stations during competition.

**Frustrations:**  
- Timing-based movements failed in some cases; small variations caused errors.

**Reflection:**  
- Timing-based control is fragile; sensor-driven logic is more reliable.

---

## 3. Conclusion

The Robot Olympics project was a challenging but rewarding experience. We learned to design, assemble, and program a mobile robot using the ORP platform with integrated sensors and actuators.  

Key takeaways:

- Team collaboration and fair task division were essential.  
- Performance varied across events due to environmental sensitivity and algorithmic limitations.  
- Hands-on problem-solving, testing, and iteration are critical for real-world robotics.  

Despite competition setbacks, the project reinforced skills in sensor integration, control algorithms, and system-level problem-solving. Most importantly, it demonstrated how meaningful hands-on engineering work can be when paired with teamwork, persistence and creativity. 

---