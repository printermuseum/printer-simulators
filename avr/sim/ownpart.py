"""Does the file drive the nozzle through plastic it has laid before? Follows the file only (that the machine went where the file says is judged elsewhere)."""
import math

CELL = 0.5    # mm: how fine the height of the part is remembered
DEEP = 0.35   # mm: less than about one layer too low is not called a crash: good files do that at seams and over supports


def way(a, b, code, w, unit):
    """points along a move, every CELL / 2; arcs (G2, G3) as Marlin draws them, in X and Y"""
    x0, y0, x1, y1 = a["X"], a["Y"], b["X"], b["Y"]
    i, j, r = ((w.get(k) or 0) * unit for k in "IJR")
    if code in ("G2", "G3") and (i or j or r):
        cw = code == "G2"
        if r and (x0, y0) != (x1, y1):
            dx, dy = x1 - x0, y1 - y0
            d = math.hypot(dx, dy)
            h = math.sqrt(max(0.0, r * r - d * d / 4)) * (-1 if cw != (r < 0) else 1)
            i, j = dx / 2 - dy / d * h, dy / 2 + dx / d * h
        cx, cy, rad = x0 + i, y0 + j, math.hypot(i, j)
        s = math.atan2(y0 - cy, x0 - cx)
        turn = math.atan2(y1 - cy, x1 - cx) - s
        if cw:
            turn = turn - 2 * math.pi if turn >= -1e-9 and (turn > 1e-9 or (x0, y0) == (x1, y1)) else turn
        else:
            turn = turn + 2 * math.pi if turn <= 1e-9 and (turn < -1e-9 or (x0, y0) == (x1, y1)) else turn
        n = max(1, math.ceil(abs(turn) * rad / (CELL / 2)))
        for k in range(n + 1):
            yield cx + rad * math.cos(s + turn * k / n), cy + rad * math.sin(s + turn * k / n), a["Z"] + (b["Z"] - a["Z"]) * k / n
        return
    n = max(1, math.ceil(math.hypot(x1 - x0, y1 - y0) / (CELL / 2)))
    for k in range(n + 1):
        yield x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n, a["Z"] + (b["Z"] - a["Z"]) * k / n


class Part:
    def __init__(self):
        self.top, self.hits, self.first = {}, 0, ""

    def move(self, line, code, w, unit, a, b, fed):
        """a, b: where the nozzle is before and after, by axis (frame, mm, nozzle); fed: filament pushed out on the way"""
        if any(p[k][0] != "abs" for p in (a, b) for k in "XYZ"):
            return  # after a G28 only the firmware knows the place
        a, b = ({k: p[k][1] for k in "XYZ"} for p in (a, b))
        flat = a["X"] != b["X"] or a["Y"] != b["Y"] or code in ("G2", "G3")
        laid, hit = {}, None
        for x, y, z in way(a, b, code, w, unit):
            c = (math.floor(x / CELL), math.floor(y / CELL))
            t = self.top.get(c)
            if t is not None and t - z > DEEP and (hit is None or t - z > hit[3] - hit[2]):
                hit = (x, y, z, t)
            if fed > 0 and flat:
                laid[c] = max(z, laid.get(c, z))
        if hit:
            self.hits += 1
            self.first = self.first or f"'{line}' takes the nozzle through the print at X{hit[0]:.1f} Y{hit[1]:.1f}: Z {hit[2]:.2f}, the part is {hit[3]:.2f} mm high there"
        for c, z in laid.items():
            self.top[c] = max(z, self.top.get(c, z))
