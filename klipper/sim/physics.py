"""Physics of the simulated machines, with where each number comes from.

The equations run in sim/world/devices.c; this file holds the parts and turns a machine file into
the flat list the simulator reads.

Heater (heat_adv in devices.c), a block with one temperature T and a sensor Ts lagging behind it:
    capacity * dT/dt = watts * on - (loss + fan_loss * fan) * (T - ambient)
    lag * dTs/dt     = T - Ts
`capacity` J/K = mass x specific heat; `loss` W/K = holding power / temperature rise; `lag` s = how
slowly the thermistor bead follows. Everything marked assumed is an estimate, not a measurement:
good for "does the firmware notice", not for tuning a PID.

Thermistor: Steinhart-Hart 1/T = a + b ln R + c ln^3 R, in a divider with the board's pull-up.
End switches and probes close at a place (sw_pressed). An axis that is driven past its room stays
where it is, the motor loses those steps, and an event says so (axis_move).
Steps count only while the driver is enabled and its registers say it is on (drv_on), with the
microstep setting and both-edges setting the firmware wrote into it (on_step).
"""
import math

PARTS = {
    # 16x23x11.5 mm aluminium block 11 g x 0.90 J/gK = 10 J/K, brass nozzle 3 g x 0.38 = 1.2, cartridge
    # and break about 3: 14 J/K. Held at 200 C with about 10 W: 0.055 W/K. 40 W cartridge at its rated
    # voltage. Sum checks out with the usual "20 to 200 C in a bit over a minute". All assumed.
    'hotend-v6-40w': dict(watts=40, capacity=14, loss=0.055, lag=1.5, fan_loss=0.03, limit=300),
    # Mosquito-size hotend with a 50 W cartridge: heavier copper parts (assumed)
    'hotend-hf-50w': dict(watts=50, capacity=17, loss=0.06, lag=1.2, fan_loss=0.03, limit=460),
    # Voron V0: small hotend, 40 W... block 7 g + nozzle (assumed)
    'hotend-small-40w': dict(watts=40, capacity=10, loss=0.05, lag=1.2, fan_loss=0.03, limit=300),
    # 300x300x6.35 mm cast aluminium plate 1.54 kg x 0.90 = 1390 J/K, 750 W mains pad; loss 12 W/m2K over
    # both faces of 0.09 m2 with one insulated: about 1.6 W/K (assumed)
    'bed-300-alu-750w': dict(watts=750, capacity=1390, loss=1.6, lag=6, limit=150),
    # 120x120x6 mm plate 0.23 kg: 210 J/K, 60 W pad (assumed), loss 0.3 W/K
    'bed-120-alu-60w': dict(watts=60, capacity=210, loss=0.3, lag=4, limit=150),
    # 350x350x8 mm plate 2.65 kg: 2380 J/K, 750 W mains pad, 2.2 W/K (assumed)
    'bed-350-alu-750w': dict(watts=750, capacity=2380, loss=2.2, lag=8, limit=150),
}


def beta(b):
    'coefficients of a 100k thermistor given by its beta value'
    return (1 / 298.15 - math.log(1e5) / b, 1 / b, 0.0)


def three_points(*p):
    'Steinhart-Hart through three (temperature C, resistance) points of a data sheet'
    (t1, r1), (t2, r2), (t3, r3) = p
    L = [math.log(r) for r in (r1, r2, r3)]
    Y = [1 / (t + 273.15) for t in (t1, t2, t3)]
    g2 = (Y[1] - Y[0]) / (L[1] - L[0])
    g3 = (Y[2] - Y[0]) / (L[2] - L[0])
    c = (g3 - g2) / (L[2] - L[1]) / sum(L)
    b = g2 - c * (L[0] ** 2 + L[0] * L[1] + L[1] ** 2)
    a = Y[0] - (b + L[0] ** 2 * c) * L[0]
    return (a, b, c)


THERMISTORS = {
    # Resistance points as the makers' tables give them (same points Klipper's temperature_sensors.cfg cites)
    'epcos-b57560g104f': three_points((25, 100000), (150, 1641.9), (250, 226.15)),
    'semitec-104gt-2': three_points((20, 126800), (150, 1360), (300, 80.65)),
    'semitec-104nt-4': three_points((25, 100000), (160, 1074), (300, 82.78)),
    'slice-450': three_points((25, 500000), (200, 3734), (400, 240)),
    'generic-3950': three_points((25, 100000), (150, 1770), (250, 230)),
    'ntc-10k-fan': three_points((0, 32116), (40, 5309), (80, 1228)),
}

UNITS = ('mcu', 'axis', 'motor', 'switch', 'probe', 'heater', 'fan', 'led')
PLAIN = {'edits', 'title', 'engine', 'level', 'level_why', 'config', 'includes', 'client', 'completion', 'print', 'vars', 'host_mcu', 'notes', 'linux_mcu'}


def world_lines(machine):
    'the machine file as the lines sim/world reads'
    out = []

    def line(kind, d):
        d = dict(d)
        if 'part' in d:
            d = {**PARTS[d.pop('part')], **d}
        if 'thermistor' in d:
            d['sh'] = '%.10g,%.10g,%.10g' % THERMISTORS[d.pop('thermistor')]
        for k, v in d.items():
            if isinstance(v, bool):
                d[k] = int(v)
        out.append('\t'.join([kind] + ['%s=%s' % kv for kv in d.items()]))
    for kind in ('mcu', 'kinematics', 'bed', 'axis', 'motor', 'switch', 'probe', 'bltouch', 'fan', 'heater', 'led', 'sx1509'):
        v = machine.get(kind)
        for d in (v if isinstance(v, list) else [v] if v else []):
            line(kind, d)
    unknown = {k for k in machine if k[0] != '_'} - PLAIN - {'mcu', 'kinematics', 'bed', 'axis', 'motor', 'switch', 'probe', 'bltouch', 'fan', 'heater', 'led', 'sx1509'}
    if unknown:
        raise SystemExit('machine file: unknown part(s) %s' % ', '.join(sorted(unknown)))
    return out
