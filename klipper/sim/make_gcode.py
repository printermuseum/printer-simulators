"""A small print in the form slicers write it: start macro, perimeters and infill per layer, end macro.
Real sliced files work too: sim run ... --gcode FILE."""
import math


def square(m, size=16, layers=3, layer=0.2, width=0.45, speed=40, travel=100):
    p = m['print']; v = {'nozzle': p['nozzle'], 'bed_temp': p.get('bed_temp', 0)}
    cx, cy = p['bed'][0] / 2, p['bed'][1] / 2
    k = layer * width / (math.pi * (1.75 / 2) ** 2)     # mm of filament per mm of line
    o = ['; %d x %d x %.1f mm square, %d layers, made by sim/make_gcode.py' % (size, size, layer * layers, layers)]
    o += [p['start'].format(**v), 'G21', 'G90', 'M83', 'G92 E0']
    used = 0
    for n in range(layers):
        z = layer * (n + 1)
        o += [';LAYER_CHANGE', ';Z:%.2f' % z, 'G1 Z%.2f F600' % z]
        if n == 1:
            o.append('M106 S255')
        for ring in range(2):
            r = size / 2 - width * (ring + .5); pts = [(-r, -r), (r, -r), (r, r), (-r, r), (-r, -r)]
            o.append('G1 X%.3f Y%.3f F%d' % (cx + pts[0][0], cy + pts[0][1], travel * 60)); o.append(';TYPE:%s' % ('External perimeter' if ring == 0 else 'Perimeter'))
            if n or ring:
                o.append('G1 E0.8 F1800')
            for a, b in zip(pts, pts[1:]):
                e = k * math.dist(a, b); used += e; o.append('G1 X%.3f Y%.3f E%.5f F%d' % (cx + b[0], cy + b[1], e, speed * 60))
            o.append('G1 E-0.8 F1800')
        r = size / 2 - width * 2.2; y = -r; d = 1; step = width * 2
        o += ['G1 X%.3f Y%.3f F%d' % (cx - r, cy - r, travel * 60), ';TYPE:Internal infill', 'G1 E0.8 F1800']
        while y <= r:
            q = (cx + r * d, cy + y); e = k * 2 * r; used += e; o.append('G1 X%.3f Y%.3f E%.5f F%d' % (*q, e, speed * 60)); y += step; d = -d
            if y <= r:
                e = k * step; used += e; o.append('G1 X%.3f Y%.3f E%.5f' % (q[0], cy + y, e))
        o.append('G1 E-0.8 F1800')
    o += ['M107', '; filament used [mm] = %.2f' % used, p['end'].format(**v)]
    return '\n'.join(o) + '\n'
