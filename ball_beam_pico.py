# Ball-and-beam PID controller for Raspberry Pi Pico (MicroPython)
# Wiring: RCWL-1601 (3.3 V-safe, HC-SR04 compatible) TRIG -> GP3, ECHO -> GP2, VCC -> 3V3
#         SG92R signal -> GP15, servo power from a separate 5 V supply, grounds tied together

from machine import Pin, PWM, time_pulse_us
import time

TRIG = Pin(3, Pin.OUT)
ECHO = Pin(2, Pin.IN)
servo = PWM(Pin(15))
servo.freq(50)

# ---- Tune these ----
SETPOINT = 18.5      # target ball distance from sensor (cm) -- beam center in the CAD model
KP, KI, KD = 2.78, 0.0, 1.59  # gains from the Nelder-Mead tuning in ballbeam_sim.py
LEVEL = 90           # servo angle (deg) where the beam is level -- calibrate this first
MAX_TILT = 50        # servo degrees; about +/-8 deg of beam tilt through the linkage
ALPHA = 0.5          # low-pass filter on distance (0 = heavy smoothing, 1 = none)
DT = 0.05            # loop period (s), ~20 Hz
SIGN = 1             # flip to -1 if the ball runs AWAY from the setpoint


def set_angle(deg):
    deg = max(0, min(180, deg))
    servo.duty_ns(int(500_000 + deg / 180 * 2_000_000))  # 0.5-2.5 ms pulse


def distance_cm():
    TRIG.low(); time.sleep_us(2)
    TRIG.high(); time.sleep_us(10)
    TRIG.low()
    t = time_pulse_us(ECHO, 1, 30000)   # 30 ms timeout
    if t < 0:
        return None
    return t * 0.0343 / 2


set_angle(LEVEL)
time.sleep(1)

dist = SETPOINT
integral = 0.0
prev_err = 0.0
t0 = time.ticks_ms()

print("time_s,dist_cm,error,angle")   # CSV header -> copy into Python/Excel to plot
while True:
    d = distance_cm()
    if d is not None and 2 < d < 40:        # ignore bad echoes
        dist = ALPHA * d + (1 - ALPHA) * dist

    err = dist - SETPOINT
    integral = max(-50, min(50, integral + err * DT))   # anti-windup clamp
    deriv = (err - prev_err) / DT
    prev_err = err

    u = SIGN * (KP * err + KI * integral + KD * deriv)
    u = max(-MAX_TILT, min(MAX_TILT, u))
    set_angle(LEVEL + u)

    t = time.ticks_diff(time.ticks_ms(), t0) / 1000
    print("{:.2f},{:.1f},{:.1f},{:.1f}".format(t, dist, err, LEVEL + u))
    time.sleep(DT)
