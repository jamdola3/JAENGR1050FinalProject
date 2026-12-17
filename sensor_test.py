# Component test 1: RCWL-1601 ultrasonic sensor (MicroPython, Raspberry Pi Pico)
# Wiring: VCC -> 3V3 (pin 36), GND -> GND, Trig -> GP3, Echo -> GP2
# Hold the ball (or your hand) at 5, 10, 20 and 30 cm and compare to a ruler.
from machine import Pin, time_pulse_us
import time

TRIG, ECHO = Pin(3, Pin.OUT), Pin(2, Pin.IN)

def distance_cm():
    TRIG.low(); time.sleep_us(2)
    TRIG.high(); time.sleep_us(10); TRIG.low()
    t = time_pulse_us(ECHO, 1, 30000)
    return None if t < 0 else t * 0.0343 / 2

while True:
    d = distance_cm()
    print("no echo" if d is None else "{:.1f} cm".format(d))
    time.sleep(0.2)
