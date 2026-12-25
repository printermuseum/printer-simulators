#!/usr/bin/env python3
"""The shared heat model against numbers that do not come from it."""
import math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim"))
import physics as p
bad = 0
def check(name, ok, detail):
    global bad; bad += not ok; print("  ok " if ok else "  BAD", name + ":", detail)
# ADC value (of 1024) and temperature: Marlin 2.0.9.7, thermistor_1.h (EPCOS B57560G104F, 4.7 kOhm pull-up)
TABLE = [(23, 300), (35, 270), (48, 250), (66, 230), (92, 210), (109, 200), (131, 190), (156, 180), (187, 170), (224, 160), (268, 150), (320, 140), (379, 130), (445, 120), (516, 110), (591, 100), (665, 90), (737, 80), (801, 70), (857, 60), (903, 50), (939, 40), (966, 30), (985, 20)]
worst = 0
for v, t in TABLE:
    lo, hi = -20.0, 400.0
    for _ in range(60):
        m = (lo + hi) / 2
        if p.ratio(m) > v / 1024: lo = m
        else: hi = m
    worst = max(worst, abs(lo - t))
check("thermistor curve against the published table", worst <= 1.1, f"worst {worst:.2f} C over {len(TABLE)} points, 20-300 C")
h = p.Heater(3.0, 160); n = 0
while h.T < 200: h.step(0.05, 1); n += 1
exact = -160 * math.log(1 - 175 / 480)
check("nozzle 25 -> 200 C", abs(n * 0.05 - exact) < 0.1, f"{n * 0.05:.2f} s, formula {exact:.2f} s")
for _ in range(40000): h.step(0.05, 1)
check("a heater that stays on runs away", h.T > 450, f"{h.T:.0f} C")
for _ in range(int(160 / 0.05)): h.step(0.05, 0)
check("cools by 1/e in one tau", abs((h.T - 25) - 480 / math.e) < 1, f"{h.T:.1f} C")
h.fault("open"); a = h.ratio(); h.fault("short"); b = h.ratio(); h.fault("stuck"); c = h.ratio(); h.step(60, 1)
check("sensor faults", a == 1 and b == 0 and c == h.ratio() and p.ratio(h.T) != c, "open 1, shorted 0, stuck does not move")
pts = [(20, 140000), (190, 490), (255, 109)]; c = p.through(pts)
check("curve through three points", max(abs(p.ohm(t, c) / r - 1) for t, r in pts) < 1e-6 and all(p.ohm(t, c) > p.ohm(t + 1, c) for t in range(0, 300)), f"meets {pts}, falls all the way; {p.ohm(50, c):.0f} ohm at 50 C")
sys.exit(bad > 0)
