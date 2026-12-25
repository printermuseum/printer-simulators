"""Shared physics of heaters, sensors, end switches and axes, for the engines that need a plant of their own.
(The MINI404 engine uses the emulator's own plant; its numbers are in machines/prusa-mini.toml.)

HEATERS   dT/dt = duty * rate - (T - room) / tau        [C, s]
  rate = heating speed at full power without losses, tau = cooling time constant. Everything else follows:
  the hottest it can get is room + rate * tau.
  Nozzle, 40 W cartridge in a V6/MK8-size block: rate 3.0 C/s, tau 160 s. Check: 25 -> 200 C in 72 s, ceiling 505 C.
    ASSUMED size of the numbers, from energy: 40 W / (13 J/K) = 3.1 C/s; 13 J/K = 12 g aluminium block + heater +
    nozzle (0.9 J/gK) = 11-14 J/K. A runaway heater really passes 400 C, so the model must be able to.
  Bed, 235 x 235 x 4 mm, 220-270 W at 24 V: rate 0.40 C/s, tau 500 s. Check: 25 -> 60 C in 99 s, ceiling 225 C.
    ASSUMED, from energy: 235 x 235 x 3 mm aluminium + glass is about 600 J/K; 240 W / 600 = 0.40 C/s.
SENSORS   Thermistor to ground, pull-up to the ADC reference (4.7 kOhm on all boards here):
  ln R(T) = c0 + c1 u + c2 u^2 + c3 u^3, u = 1000 / T[K], R in ohm; ratio = R / (R + pullup). The four numbers are a least-squares fit
  through the EPCOS B57560G104F table that Marlin ships as sensor 1 (Marlin 2.0.9.7, thermistor_1.h), good to 1 C from 20 to 300 C
  (tests/test_physics.py). So "the firmware reads what the block has" is not a proof of the table itself; that the reading
  goes through pin, ADC, DMA and the firmware's own table is what the runs prove.
  open wire: ratio 1. Shorted: ratio 0. "stuck": reads the temperature it had, whatever the heater does.
AXES      position = steps / steps_per_mm. The frame is hard at both ends: steps past it are lost (the motor skips)
  and counted as "lost", and one event says that the axis hit the frame. An end switch closes at its place.
"""
import math

ROOM = 25.0
CURVE = (-3.17782, 4.41716, 0.12934, -0.04275)

class Heater:
    def __init__(s, rate, tau, room=ROOM, pullup=4700.0, curve=None, inline=0.0):
        s.curve = through(curve) if curve else CURVE; s.inline = inline
        s.rate, s.tau, s.room, s.pullup = rate, tau, room, pullup
        s.T = room; s.duty = 0.0; s.mode = None; s.stuck = room
    def step(s, dt, duty):
        s.duty = duty
        ceil = s.room + duty * s.rate * s.tau
        s.T = ceil + (s.T - ceil) * math.exp(-dt / s.tau)
    def fault(s, mode):          # None, "open", "short", "stuck"
        s.mode, s.stuck = mode, s.T
    def ratio(s):
        if s.mode == "open": return 1.0
        if s.mode == "short": return 0.0
        return ratio(s.stuck if s.mode == "stuck" else s.T, s.pullup, s.curve, s.inline)

def through(p):
    """three measured points [C, ohm] -> Steinhart-Hart, 1/T = a + b L + c L^3 with L = ln R: what g2core computes from its three points"""
    (x, l), (y, m), (z, n) = [(1 / (t + 273.15), math.log(r)) for t, r in p]
    c = ((x - y) / (l - m) - (x - z) / (l - n)) / ((l*l + l*m + m*m) - (l*l + l*n + n*n)); b = (x - y) / (l - m) - c * (l*l + l*m + m*m); return ("sh", x - b * l - c * l ** 3, b, c)
def ohm(t, curve=CURVE):
    if curve[0] == "sh":
        _, a, b, c = curve; lo, hi = -5.0, 14.0          # rises with L over this range (up to 1.2 MOhm)
        for _ in range(60):
            m = (lo + hi) / 2; lo, hi = (m, hi) if a + b * m + c * m ** 3 < 1 / (t + 273.15) else (lo, m)
        return math.exp(lo)
    u = 1000 / (t + 273.15); return math.exp(sum(c * u ** i for i, c in enumerate(curve)))
def ratio(t, pullup=4700.0, curve=CURVE, inline=0.0):
    r = ohm(t, curve) + inline; return r / (r + pullup)
