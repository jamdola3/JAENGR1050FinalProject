# Component test 2: SG92R micro servo on a separate 5 V supply (MicroPython, Raspberry Pi Pico)
# Wiring: orange -> GP15, red -> +5 V from the wall supply, brown -> supply GND,
#         and supply GND also tied to a Pico GND pin (shared ground)
from machine import Pin, PWM
import time

servo = PWM(Pin(15)); servo.freq(50)

def set_angle(deg):
    deg = max(0, min(180, deg))
    servo.duty_ns(int(500_000 + deg / 180 * 2_000_000))

for deg in (90, 45, 90, 135, 90):     # sweep: center, one way, center, other way, center
    print("servo ->", deg)
    set_angle(deg)
    time.sleep(1)
