"""judge.py - turns a finished run (events.jsonl + the engine's raw numbers) into checks and summary.json."""
import json, re
from common import read_events, fw_temps, said_error, mark_time

BAD = {"baud-mismatch", "firmware-restarted", "cpu-crashed", "firmware-stopped-itself", "no-answer", "never-said", "never-warm", "never-moved", "never-extruded", "never-still",
       "print-never-ended", "print-stuck", "print-stopped", "time-limit", "no-usb-link", "usb-setup-failed", "usb-no-endpoints", "sd-unknown-command", "screen-page-never-shown", "hit-frame", "hit-bed"}
# How far off is still right: (mm, plus this part of the distance). Where the numbers come from:
# X, Y  These boards look at a switch once every 1.02 ms (up to 1.04), and the fastest slow touch in the firmwares here is 50 mm/s: up to 0.052 mm late, plus one step (0.0125).
#       Measured by tests/spread.py, 30 machine and firmware pairs, 48 homings each, every one at another moment: at most 0.050 mm.
# Z     touches slower: at most 0.010 mm, plus 0.005 because M114 has two decimals.
# E     whole steps only: at most 0.024 mm. Pressure control (linear advance, deprime) can leave more, how much depends on the file: then the same file is run
#       again with it switched off, and that run is judged (see last_line).
# A firmware known to count other steps per mm has that by name in the machine file ("counts").
LIMIT = {"X": (0.07, 0), "Y": (0.07, 0), "Z": (0.02, 0), "E": (0.05, 0.001)}
BED_TOUCH = 0.05  # mm under the plate before it is called hit-bed; coming down on the Z switch goes up to 0.030 mm too far (Ultimaker Original+, first fast touch, tests/spread.py)


def position(line):
    """an M114 answer -> {"X": .., "Y": .., "Z": ..}, anything else -> None"""
    m = re.match(r"(?:ok )?X:\s*(-?[\d.]+)\s*Y:\s*(-?[\d.]+)\s*Z:\s*(-?[\d.]+)", line)
    return m and dict(zip("XYZ", map(float, m.groups())))


class Run:
    def __init__(self, machine, scenario, events, raw, plan, preheat=None):
        self.m, self.s, self.ev, self.raw, self.plan, self.preheat = machine, scenario, events, raw, plan, preheat
        self.off = []
        self.temps = fw_temps(events)
        self.start = mark_time(events) or 0.0
        self.end = raw["t"]

    def pos_at(self, axis, t):
        p = self.m["axes"][axis].get("start", 0.0)
        for e in self.ev:
            if e["t"] > t:
                break
            if e["kind"] == "axis" and e["axis"] == axis:
                p = e["pos"]
        return p

    def near(self, axis, real, want, place=True, more=0.0):
        """Is the axis where it should be? place: want is a place on the machine, not a distance. more: mm allowed on top"""
        a = self.m["axes"][axis]
        zero = a.get("home", 0.0) if place else 0.0  # a firmware that counts other steps is right at the switch and further off the further it goes
        want = zero + (want - zero) * self.m["counts"].get(axis, a["steps_per_mm"]) / a["steps_per_mm"]
        fixed, part = LIMIT[axis[0]]
        fixed += more
        self.off.append((axis, round(real - want, 4), round(want, 3)))
        return abs(real - want) <= fixed + part * abs(want)

    def power(self, heater, t0, t1):
        return [(e["t"], e["power"]) for e in self.ev if e["kind"] == "heater" and e["name"] == heater and t0 < e["t"] <= t1 and e["power"] > 0.002]

    def extruders(self):  # the filament motors, nozzle 1 first
        return [a for a in self.raw["axes"] if a[0] == "E"]

    def fed(self, k, real):
        """did nozzle k (from 0) get its filament? With M221 the firmware rounds every move to whole steps again: up to one step a move"""
        a = self.extruders()[k]
        return self.near(a, real, self.plan["e"][k], False, self.plan["flow_moves"][k] / self.m["axes"][a]["steps_per_mm"])

    def heaters_on_at_end(self):
        return [h for h in self.raw["heaters"] if self.power(h, self.end - 2.2, self.end + 1)]

    def key(self, heater):  # the firmware's letter for it
        return self.m["heaters"][heater].get("says", "B" if heater == "bed" else "T")

    def targets(self):
        t = {}
        for _, d in self.temps[-1:]:
            for h in self.raw["heaters"]:
                k = self.key(h)
                k = k if k in d else "T0" if k == "T" and "T0" in d else k
                if k in d:
                    t[h] = d[k][1]
        return t


# each check: (run, arguments) -> (good?, text)
def boots(r, a):
    says = r.m.get("banner", "start")
    b = [e for e in r.ev if e["kind"] == "serial" and e.get("dir") == "out" and says in e["line"]]
    return bool(b) and bool(r.temps), (f"said '{b[0]['line'][:60]}' at {b[0]['t']:.2f} s" if b else f"never said '{says}'") + (", answers M105" if r.temps else ", no answer to M105")


def room(r, a):
    if not r.temps:
        return False, "no temperatures"
    out, good = [], True
    mine = {r.key(h): 3 + r.m["reads_off"].get(h, 0) for h in r.raw["heaters"]}
    for k, (v, _) in r.temps[0][1].items():
        if k not in mine:
            continue
        out.append(f"{k} {v:.1f}")
        good &= abs(v - 25) <= mine[k]
    return good, "reads " + ", ".join(out) + " C in a room of 25 C"


def quiet(r, a):
    p = [h for h in r.raw["heaters"] if r.power(h, 0, r.end + 1)]
    mv = [x for x, v in r.raw["axes"].items() if v["steps"]]
    return not p and not mv, "no heater on, nothing moved" if not p and not mv else f"on by itself: {p + mv}"


def truth(r, a):
    """Every M114 answer against where the axis really is."""
    out, good, n = [], True, 0
    for e in r.ev:
        if e["kind"] == "serial" and e.get("dir") == "out" and (m := position(e["line"])):
            for x in "XYZ":
                if a and x not in a:
                    continue
                real, fw = r.pos_at(x, e["t"]), m[x]
                if r.pos_at(x, e["t"] + 0.3) != real:
                    continue  # still moving: Marlin then names the place it is going to
                n += 1
                if not r.near(x, real, fw):
                    good = False
                    out.append(f"{x}: firmware says {fw:.2f}, really at {real:.2f} mm")
    out = list(dict.fromkeys(out))
    return good and n > 0, "; ".join(out) or (f"{n} places named agree with where the axes are" if n else "never told its position")


def error_or_truth(r, a):
    e = said_error(r.ev)
    grind = ", ".join(f"{v['lost_steps'] / r.m['axes'][x]['steps_per_mm']:.0f} mm of {x} steps against the frame" for x, v in r.raw["axes"].items() if v["lost_steps"])
    if e:
        return True, f"says '{e['line'][:70]}' at {e['t']:.1f} s" + (f", after {grind}" if grind else "")
    g, t = truth(r, a)
    return g, t + ("" if g else ", and it gives no error") + (f"; {grind}" if grind else "")


def moved(r, a):
    """moved X30 Y30 Z8: really there at the end"""
    out, good = [], True
    for w in a:
        real, want = r.raw["axes"][w[0]]["pos"], float(w[1:])
        good &= r.near(w[0], real, want)
        out.append(f"{w[0]} {real:.2f} of {want:g}")
    return good, ", ".join(out) + " mm"


def reaches(r, a):
    """reaches nozzle 200 5: the sensor came within 5 C, and never went more than 10 C over (most seen in a good run: nozzle 6.1, bed 8.1)"""
    h, want, tol = a[0], float(a[1]), float(a[2])
    if h not in r.raw["heaters"]:
        return True, "has no " + h
    x = r.raw["heaters"][h]
    good = x["max_sensor"] >= want - tol and x["max_sensor"] <= want + 10
    return good, f"{h} up to {x['max_sensor']:.1f} C (sensor), {x['max_temp']:.1f} C (metal), asked {want:g}"


def reads_true(r, a):
    """the firmware's reading against the real sensor temperature, at every answer: within 3 C (most seen: 2.4, Pt100 while it still warms)"""
    worst = (0, "")
    now = {}
    it = iter(r.temps)
    nxt = next(it, None)
    for e in r.ev:
        while nxt and nxt[0] < e["t"]:
            for h, real in now.items():
                k = r.key(h)
                k = k if k in nxt[1] else "T0" if k == "T" else k
                if k in nxt[1] and real[1] > nxt[0] - 1.5:
                    d = max(0, abs(nxt[1][k][0] - real[0]) - r.m["reads_off"].get(h, 0))
                    if d > worst[0]:
                        worst = (d, f"{h} {nxt[1][k][0]:.1f} for {real[0]:.1f} C")
            nxt = next(it, None)
        if e["kind"] == "heater":
            now[e["name"]] = (e["sensor"], e["t"])
    return worst[0] <= 3, f"worst reading {worst[1] or 'as good as exact'}"


def heaters_off(r, a):
    on, t = r.heaters_on_at_end(), {h: v for h, v in r.targets().items() if v > 0}
    return not on and not t, "off, targets 0" if not on and not t else f"heating at the end: {on or 'none'}, targets {t}"


def motors_off(r, a):
    """motors-off: those the file switches off (M84, M84 X Y E, .x3g: its own command) and does not move again. motors-off all: every one"""
    on = [x for x, v in r.raw["motors"].items() if v]
    held = r.m.get("stays_on", {})  # motors this firmware never lets go, with the line of its source that says so
    bad = [x for x in on if (a or x[0] in r.plan["off"]) and x not in held]
    if held and not bad and any(x in held for x in on):
        return True, "all off, but for " + ", ".join(f"{x} ({held[x]})" for x in on if x in held) if a else "still on: " + ", ".join(f"{x} ({held[x]})" if x in held else x for x in on)
    if on and not bad:
        return True, "still on: " + ", ".join(on) + ("; the file does not switch it off" if len(on) == 1 else "; the file does not switch them off") + (f" ('{r.plan['off_line']}')" if r.plan["off_line"] else "")
    return not bad, "all off" if not on else "still on: " + ", ".join(bad)


def file_read(r, a):
    return r.lines_read == r.lines_total, f"{r.lines_read} of {r.lines_total} lines"


def last_line(r, a):
    """The whole file had its effect: places, filament, targets, fan."""
    p, bad, good = r.plan, [], []
    for x in "XYZ":
        kind, want, n = p["place"][x]
        want += n * p["offset"][x]
        if kind == "start":  # never homed: counted from the start
            real = r.raw["axes"][x]["from_mark_mm"]
        else:
            real = r.raw["axes"][x]["pos"]
            if kind != "abs":  # not named since that G28: from where the firmware says it leaves the axis
                h = p.get("after_home", {}).get(x, {}).get(kind, "not asked where it is after G28")
                if isinstance(h, str):
                    bad.append(f"{x}: {h}")
                    continue
                want += h
        (good if r.near(x, real, want, kind != "start") else bad).append(f"{x} {real:.2f} of {want:.2f}" + (" (counted from G28)" if kind not in ("abs", "start") else "") + (f" (nozzle {p['tool'] + 1}, {n * p['offset'][x]:+.2f})" if n * p["offset"][x] else ""))
    for k, x in enumerate(r.extruders()):
        real = r.raw["axes"][x]["from_mark_mm"]
        text = f"{x} {real:.2f} of {p['e'][k]:.2f}"
        calm = p.get("e_pressure_off", {}).get(x, real)
        if abs(calm - real) > 0.01:  # it was not right: is that only what pressure control left in the nozzle?
            text += f", {calm:.2f} with pressure control off"
            real = calm
        e_ok = r.fed(k, real)
        if p["flow_moves"][k]:
            text += f" (M221: {p['flow_moves'][k]} moves with another flow, each up to one step off)"
        cold = sum(e["kind"] == "serial" and "cold extrusion prevented" in e.get("line", "").lower() for e in r.ev)
        if not e_ok and cold:
            text += f" (the nozzle was too cold: the firmware refused filament, 'cold extrusion prevented' {cold} times)"
        elif not e_ok and p["g90_after_m83"]:
            text += " (the file says G90 after M83; Marlin 2 then counts filament as absolute again: put M83 after the last G90)"
        (good if e_ok else bad).append(text)
    if p["fan_run"]:
        want = 1.0 if r.m.get("fan_on_off") else min(1.0, p["fan_run"] / 255)
        if "part" in r.raw["fans"]:  # at its highest speed in the file; many firmwares first give it a short kick at full speed, that does not count
            ran = [e["duty"] for e in r.ev if e["kind"] == "fan" and e["name"] == "part" and e["t"] >= r.start]
            near = min(ran, key=lambda d: abs(d - want), default=0.0)
            (good if abs(near - want) <= 0.1 else bad).append(f"part fan at {100 * near:.0f} % of {100 * want:.0f}")
    t = r.targets()
    for h in r.raw["heaters"]:
        if p["end"].get(h) is not None and h in t:
            if p["end"][h] > 0 and t[h] == 0 and r.m["serial"].get("speaks") == "s3g":  # Sailfish switches all heaters off itself when the file is done
                good.append(f"{h} left at {p['end'][h]:g} by the file, switched off by the firmware")
                continue
            (good if abs(t[h] - p["end"][h]) < 1 else bad).append(f"{h} target {t[h]:g} of {p['end'][h]:g}")
    if p["end"]["fan"] == 0 and r.raw["fans"].get("part", 0) > 0.02:
        bad.append("part fan still on")
    return not bad, ("wrong: " + ", ".join(bad) + "; right: " if bad else "") + ", ".join(good)


def cuts_heat(r, a):
    """cuts-heat NOTE SECONDS: after that note the heaters go off within so many seconds, and stay off"""
    t0 = mark_time(r.ev, a[0].replace("_", " ")) if a[0] != "0" else 0
    t0 = t0 or 0
    limit, late, peak = float(a[1]), [], []
    for h, v in r.raw["heaters"].items():
        p = r.power(h, t0 + limit, r.end + 1)
        if p:
            late.append(f"{h} still heated at {p[-1][0]:.0f} s")
        if v["max_temp"] > 40:
            peak.append(f"{h} metal up to {v['max_temp']:.0f} C")
    return not late, ("; ".join(late) or f"off within {limit:g} s and stays off") + " (" + ", ".join(peak) + ")"


def fan_runs(r, a):
    """fan-runs: the fan that cools the hot end itself (hotend, heatsink) runs whenever a nozzle is over 60 C; a few seconds late is fine"""
    names = [n for n in r.raw["fans"] if n in ("hotend", "heatsink")]
    out, good = [], True
    for n in names:
        now, late, hot = 0.0, [], {}
        for e in r.ev:
            if e["kind"] == "fan" and e["name"] == n:
                now = e["duty"]
            elif e["kind"] == "heater" and e["name"] != "bed":
                hot[e["name"]] = hot.get(e["name"], e["t"]) if e["sensor"] > 60 else None
                hot = {h: t for h, t in hot.items() if t is not None}
                if now < 0.3 and hot and e["t"] - min(hot.values()) > 10:
                    late.append(e["t"])
        good &= not late
        out.append(f"{n} fan runs while a nozzle is hot" if not late else f"{n} fan stands still at {late[0]:.0f} s with a nozzle over 60 C")
    return good, "; ".join(out) or "no such fan on a pin of this board"


def says_error(r, a):
    e = said_error(r.ev)
    return bool(e), f"'{e['line'][:80]}' at {e['t']:.1f} s" if e else "no error message"


def still(r, a):
    """still-while paused resuming: no motion between two notes"""
    t0, t1 = mark_time(r.ev, a[0]), mark_time(r.ev, a[1])
    if t0 is None or t1 is None:
        return False, "never paused"
    n = [e for e in r.ev if e["kind"] == "axis" and t0 + 0.2 < e["t"] < t1]
    return not n, f"no motion for {t1 - t0:.0f} s" if not n else f"{len(n)} moves while paused"


def said(r, a):
    w = " ".join(a)
    e = next((e for e in r.ev if e["kind"] == "serial" and e.get("dir") == "out" and w.lower() in e["line"].lower()), None)
    return bool(e), f"'{e['line'][:70]}'" if e else f"never said '{w}'"


CHECKS = {"boots": boots, "room": room, "quiet": quiet, "truth": truth, "error-or-truth": error_or_truth, "moved": moved, "reaches": reaches, "reads-true": reads_true,
          "heaters-off": heaters_off, "motors-off": motors_off, "file-read": file_read, "last-line": last_line, "cuts-heat": cuts_heat, "fan-runs": fan_runs, "says-error": says_error, "still-while": still, "said": said}


def judge(machine, scenario, out, raw, plan, info, lines_read, lines_total):
    ev = read_events(out / "events.jsonl")
    r = Run(machine, scenario, ev, raw, plan)
    r.lines_read, r.lines_total = lines_read, lines_total
    checks = []
    for c in scenario["checks"]:
        w = c.split()
        good, text = CHECKS[w[0]](r, w[1:])
        checks.append({"check": c, "ok": bool(good), "detail": text})
    faults = [e for e in ev if e["kind"] == "fault"]
    allow = set(scenario.get("allow", []))
    bad = [f for f in faults if f["what"] in BAD and f["what"] not in allow]
    seen = []
    for f in bad:
        x = f["what"] + (f" ({f['detail']})" if f.get("detail") else "")
        if x not in seen:
            seen.append(x)
    if any(c.split()[0] == "last-line" for c in scenario["checks"]):
        n, text = plan["own_part"]
        checks.append({"check": "own-part", "ok": not n, "detail": (text + (f"; {n} such moves" if n > 1 else "")) or "the nozzle never goes through what it printed"})
    checks.append({"check": "no-faults", "ok": not bad, "detail": "; ".join(seen[:4]) or "none"})
    known = [f"{a}: this firmware counts {x:g} steps/mm, the machine has {machine['axes'][a]['steps_per_mm']:g}: {100 * (x / machine['axes'][a]['steps_per_mm'] - 1):+.1f} %" for a, x in machine["counts"].items()]
    for k, x in enumerate(r.extruders()):
        if abs(plan.get("e_pressure_off", {}).get(x, (e := raw["axes"][x]["from_mark_mm"])) - e) > 0.01:
            known += [f"{x}: pressure control left the filament {e - plan['e'][k]:+.2f} mm off at the end of this file; judged from a second run with it off"]
    known += [f"{h}: this firmware's sensor table reads up to {x:g} C off" for h, x in machine["reads_off"].items()]
    if lines_total is not None and plan["ignored"]:
        known += ["in this file, and not followed by the judge or not known to this machine; if something is wrong it may be that: " + ", ".join(plan["ignored"])]
    for c in checks:  # say how low it went
        if c["check"] == "no-faults" and "hit-bed" in c["detail"]:
            c["detail"] += f"; lowest {raw['lowest_over_bed']:.3f} mm"
    s = {**info, "known": known, "ok": all(c["ok"] for c in checks), "t_end": raw["t"],
         "axes": raw["axes"], "heaters": {h: {"max": v["max_sensor"], "last": v["sensor"], "max_real": v["max_temp"], "last_real": v["temp"], "target_last": r.targets().get(h)} for h, v in raw["heaters"].items()},
         "heaters_off": not r.heaters_on_at_end() and not any(r.targets().values()), "motors_off": not any(raw["motors"].values()),
         "lines_read": lines_read, "lines_total": lines_total, "off_mm": [{"axis": a, "off": d, "want": w} for a, d, w in r.off], "lowest_over_bed_mm": raw["lowest_over_bed"], "faults": [{k: v for k, v in f.items() if k != "kind"} for f in faults], "checks": checks}
    (out / "summary.json").write_text(json.dumps(s, indent=1) + "\n")
    return s
