# Component test 3: sense -> compute -> act on real hardware (MicroPython, Raspberry Pi Pico)
# The servo arm follows an object in front of the sensor: 5 cm -> 45 deg, 30 cm -> 135 deg.
# Wiring: same as sensor_test.py and servo_test.py together (shared ground!).
from machine import Pin, PWM, time_pulse_us
import time

TRIG, ECHO = Pin(3, Pin.OUT), Pin(2, Pin.IN)
servo = PWM(Pin(15)); servo.freq(50)

NEAR, FAR = 5.0, 30.0          # cm
ANG_NEAR, ANG_FAR = 45, 135    # servo degrees
ALPHA = 0.4                    # smoothing, same filter as the controller

def distance_cm():
    TRIG.low(); time.sleep_us(2)
    TRIG.high(); time.sleep_us(10); TRIG.low()
    t = time_pulse_us(ECHO, 1, 30000)
    return None if t < 0 else t * 0.0343 / 2

def set_angle(deg):
    deg = max(0, min(180, deg))
    servo.duty_ns(int(500_000 + deg / 180 * 2_000_000))

filt = (NEAR + FAR) / 2
print("time_s,dist_cm,servo_deg")
t0 = time.ticks_ms()
while True:
    d = distance_cm()
    if d is not None and 2 < d < 60:
        filt = ALPHA * min(max(d, NEAR), FAR) + (1 - ALPHA) * filt
    ang = ANG_NEAR + (filt - NEAR) / (FAR - NEAR) * (ANG_FAR - ANG_NEAR)
    set_angle(ang)
    print("{:.2f},{:.1f},{:.0f}".format(time.ticks_diff(time.ticks_ms(), t0) / 1000, filt, ang))
    time.sleep(0.05)
