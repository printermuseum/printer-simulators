"""avr.py - engine for 8-bit boards: makes the run file for sim/bin/avrsim from the machine and the scenario, runs it, reads it back."""
import json, re, subprocess, tempfile, time
from pathlib import Path
import tomllib
from common import ROOT, SimError, find_config, find_file, gcode_plan, make_card, mark_time, print_seconds, read_events, replay_home
import judge
from x3g import SIZE, from_x3g, to_x3g

PHYS = tomllib.loads((ROOT / "sim" / "physics.toml").read_text())
BIN = ROOT / "sim" / "bin" / "avrsim"

# which pin each timer output drives (data sheets): a machine file's "pwm" only counts on that pin, on any other the output is just switched by hand
PWM = {"atmega2560": "0A PB7 0B PG5 1A PB5 1B PB6 1C PB7 2A PB4 2B PH6 3A PE3 3B PE4 3C PE5 4A PH3 4B PH4 4C PH5 5A PL3 5B PL4 5C PL5",
       "atmega1284p": "0A PB3 0B PB4 1A PD5 1B PD4 2A PD7 2B PD6 3A PB6 3B PB7", "at90usb1286": "0A PB7 0B PD0 1A PB5 1B PB6 1C PB7 2A PB4 2B PD1 3A PC6 3B PC5 3C PC4"}
PWM["atmega1280"] = PWM["atmega2560"]


def pwm(m, x):
    p = PWM[m["mcu"]].split()
    return x["pwm"] if "pwm" in x and dict(zip(p[::2], p[1::2])).get(x["pwm"]) == x["pin"] else "-"


def sensor_table(name):
    """what the pin reads, in mV, for every degree from 0 to 600"""
    s = PHYS["sensors"][name]
    if s["kind"] == "ntc":
        import math
        pts = [(t, math.log(r)) for t, r in s["table"]]
        def mv(t):
            i = 0
            while i < len(pts) - 2 and pts[i + 1][0] < t:
                i += 1
            (a, x), (b, y) = pts[i], pts[i + 1]
            r = math.exp(x + (y - x) * (t - a) / (b - a))
            return 5000 * r / (r + s["pullup"])
    elif s["kind"] == "pt100-amp":
        def mv(t):
            r = 100 * (1 + 3.9083e-3 * t - 5.775e-7 * t * t)
            return min(5000, 5000 * r / (r + s["pullup"]) * s["gain"])
    elif s["kind"] == "linear":
        def mv(t):
            return min(5000, s["zero"] + s["mv_per_c"] * t)
    elif s["kind"] == "thermocouple-k":  # NIST ITS-90, in mV against 0 C; the chip on the board adds its own temperature again
        c, a0, a1, a2 = [-0.017600413686, 0.038921204975, 1.8558770032e-05, -9.9457592874e-08, 3.1840945719e-10, -5.6072844889e-13, 5.6075059059e-16, -3.2020720003e-19, 9.7151147152e-23, -1.2104721275e-26], 0.1185976, -0.0001183432, 126.9686
        import math
        def mv(t):
            return sum(k * t ** i for i, k in enumerate(c)) + a0 * math.exp(a1 * (t - a2) ** 2)
        s = {**s, "open": 9999, "short": round(mv(PHYS["ambient"]), 4)}
    else:
        raise SimError("unknown sensor kind " + s["kind"])
    return s, [mv(t) for t in range(0, 601)]


def hexbin(path):
    m, base = {}, 0
    for l in open(path):
        l = l.strip()
        if not l.startswith(":"):
            continue
        b = bytes.fromhex(l[1:])
        n, a, t, d = b[0], b[1] << 8 | b[2], b[3], b[4:4 + b[0]]
        if t == 0:
            for i, x in enumerate(d):
                m[base + a + i] = x
        elif t in (2, 4):
            base = int.from_bytes(d, "big") << (4 if t == 2 else 16)
    out = bytearray(b"\xff" * (max(m) + 1))
    for k, v in m.items():
        out[k] = v
    return bytes(out)


def tohex(b):
    o = []
    for a in range(0, len(b), 16):
        d = b[a:a + 16]
        r = bytes([len(d), a >> 8, a & 255, 0]) + d
        o.append(":" + (r + bytes([-sum(r) & 255])).hex().upper())
    return "\n".join(o) + "\n:00000001FF\n"


def nozzle_names(m):
    return {h for h in m["heaters"] if h.startswith("nozzle")}


def spms(m):
    """steps per mm of X, Y, Z and of the two filament motors an .x3g file knows"""
    e = [a["steps_per_mm"] for n, a in m["axes"].items() if n[0] == "E"]
    return [m["axes"][a]["steps_per_mm"] for a in "XYZ"] + (e * 2)[:2]


def expand(steps, m, v, front):
    """scenario steps -> steps of the simulator. '[bed]' in front: only for machines that have it."""
    has = nozzle_names(m) | set(m["heaters"]) | ({"sd"} if "sd" in m else set()) | set(m.get("switches", {})) | {front}
    if "bed" in has and not m.get("bed_first"):  # some firmware heats the bed first and the nozzle only when that is done
        has.add("bed+nozzle")
    out = []
    for s in steps:
        if s.startswith("["):
            k, s = s[1:].split("]", 1)
            if (k[1:] not in has) if k.startswith("!") else (k in has):
                s = s.strip()
            else:
                continue
        for k, x in v.items():
            s = s.replace("{" + k + "}", f"{x:g}" if isinstance(x, float) else str(x))
        if s == "boot":
            out += ["link 20", f"sleep {m.get('boot_s', 4)}", "send 10 M105"]
        elif s == "start-print" and front == "sd":
            out += ["send 10 M21", "send 10 M23 t.gco", "mark", "send 10 M24"]
        elif s == "start-print":
            out += ["mark", "fork"]
        elif s == "print-done" and front == "sd":
            out += ["waitfor 1500 Done printing file", "idle 2 120"]
        elif s == "print-done":
            out += ["streamed 1500", "idle 2 120"]
        elif s == "pause":
            out += ["pause"] if front == "sd" else ["hold 1"]
        elif s == "resume":
            out += ["resume"] if front == "sd" else ["hold 0"]
        else:
            out.append(s)
    return out


class Board:
    """One simulated board with its machine, wired as the machine file says."""

    def __init__(self, m, scenario, flash, front, v, td):
        self.m, self.s, self.flash, self.front, self.v, self.td = m, scenario, flash, front, v, td
        self.where = self.ends = None
        self.x3g = None  # an .x3g file given with --gcode: it goes on the card as it is

    def go(self, body, steps, eeprom, events, live=False):
        """runs `steps` with `body` as the file to print; returns (the engine's raw numbers, its messages, the EEPROM afterwards)"""
        m, scenario, td = self.m, self.s, self.td
        td.mkdir()
        (td / "p.gco").write_bytes(body.encode("latin-1"))
        long = 3 * print_seconds(body)  # a long file gets the time it needs; a print that stands still ends all the same
        steps = [re.sub(r"^(streamed|waitfor) 1500\b", lambda q: f"{q[1]} {max(1500, 900 + long):.0f}", s) for s in steps]
        c = [f"mcu {m['mcu']} {m.get('hz', 16000000)}", f"flash {self.flash}", f"limit {scenario.get('limit', 1200) if long < 300 else 2400 + long:.0f}"]
        if eeprom:
            (td / "ee.bin").write_bytes(eeprom)
            c.append(f"eeprom {td}/ee.bin")
        for n, a in m["axes"].items():
            lo, hi = a.get("travel", [0, 0])
            c.append(f"axis {n} {a['steps_per_mm']} {lo} {hi} {a.get('start', 0)} {int('travel' in a)}")
        for n, a in m["axes"].items():
            for q in a.get("motors", [a]):
                c.append(f"motor {n} {q['step']} {q['dir']} {q.get('enable', '-')} {int(q['minus'] == 'high')} {int(q.get('enable_on', 'low') == 'high')}")
        pl = m.get("plate", {})  # where the nozzle can touch the plate; not given = everywhere it can go
        c.append("bed " + " ".join(str(x) for x in (*pl.get("x", m["axes"]["X"]["travel"]), *pl.get("y", m["axes"]["Y"]["travel"]), judge.BED_TOUCH)))
        for n, s in m.get("switches", {}).items():
            p = s.get("probe", {})
            c.append(f"switch {n} {s['pin']} {s['axis']} {-1 if s['side'] == 'min' else 1} {s['at']} {int(s['closed'] == 'high')} {int(bool(p))} {p.get('x', 0)} {p.get('y', 0)} {p.get('bed_x', 0)} {p.get('bed_y', 0)}")
            if "bltouch" in s:
                c.append(f"bltouch {s['bltouch']}")
        for n, h in m["heaters"].items():
            q = {**PHYS["heaters"][h["physics"]], **h}
            s, tab = sensor_table(h["sensor"])
            c.append(f"heater {n} {h['pin']} {int(h.get('on', 'high') == 'high')} {pwm(m, h)} {h.get('adc', -1)} {q['power']} {q['heat_capacity']} {q['loss']} {q['loss_fan']} {q['follow']} {PHYS['ambient']} {s['open']} {s['short']} {h.get('fan', 'part')}")
            c.append("table 0 " + " ".join(f"{x:.{4 if s['kind'].startswith('therm') else 1}f}" for x in tab))
        for n, f in m.get("fans", {}).items():
            c.append(f"fan {n} {f['pin']} {int(f.get('on', 'high') == 'high')} {pwm(m, f)}")
        ser = m["serial"]
        c.append("usb" if ser["kind"] == "usb" else f"uart {ser['port']} {ser['baud']}")
        if ser.get("speaks") == "s3g":
            c.append("s3g")
        for a in m.get("i2c", {}).get("chips", []):  # chips that only take orders
            c.append(f"i2c {a}")
        if "ads1118" in m:
            q, names = m["ads1118"], list(m["heaters"])
            amb = sensor_table("thermocouple-k")[0]["short"]
            c.append(f"ads1118 {q['cs']} {q['sck']} {q['mosi']} {q['miso']} " + " ".join(str(names.index(x) if x in names else -1) for x in q["reads"]) + f" {amb}")
        if scenario.get("trace"):
            c.append("trace")
        scr = m.get("screen", {})
        if scr.get("kind") == "dwin":
            c.append(f"dwin {scr['port']}")
        elif scr:
            c.append(f"{scr['kind']} " + " ".join(scr["pins"]))
        if "sd" in m:
            name, data, ends = "T.GCO", body.encode("latin-1"), None
            if m["sd"].get("file") == "x3g":
                to_x3g.home = {a: m["axes"][a].get("home", 0.0) for a in "XYZ"}
                name = "t.x3g"
                data, ends = self.x3g or to_x3g(body, spms(m), len(nozzle_names(m)))
            self.where, self.ends = make_card(td / "card.img", {name: data})[name], ends
            c.append(f"sd {m['sd']['select']} {m['sd'].get('detect', '-')} {int(m['sd'].get('detect_in', 'low') == 'high')} {int(scenario.get('card', True))} {td}/card.img")
        c += [f"analog {k} {x}" for k, x in m.get("analog", {}).items()]
        for w, x in m.get("wires", {}).items():
            c.append(f"wire {w} {int(x == 'high')}")
        c.append(f"gcode {gcode_plan(body, 9)['lines']} {td}/p.gco")
        c += ["do " + s for s in steps]
        if live:
            c += ["live"]
        (td / "run.cfg").write_text("\n".join(c) + "\n")
        cmd = [str(BIN), str(td / "run.cfg"), str(events), str(td / "raw.json"), str(td / "ee.out")]
        if live:
            return subprocess.call(cmd)
        p = subprocess.run(cmd, capture_output=True, text=True, stdin=subprocess.DEVNULL)
        if p.returncode or not (td / "raw.json").is_file():
            raise SimError(f"avrsim ended with {p.returncode}: {p.stderr.strip()[-600:]}")
        return json.loads((td / "raw.json").read_text()), p.stderr, (td / "ee.out").read_bytes() if (td / "ee.out").is_file() else None


def after_home(board, plan, last, eeprom, events):
    """Where does the G28 of the file leave each axis? Homes from the same places, asks the firmware (M114) and checks its answer against the real axis.
    returns {axis: {number of the G28: place, or a text saying what is wrong}}. If the file uses a second nozzle it first asks how far that one is away (M218, M503) -> plan["offset"].
    last None: only that."""
    steps = ["link 20", f"sleep {board.m.get('boot_s', 4)}", "send 10 M105"]
    two = max(plan["tools"]) > 0
    if two:
        steps += [f"send 10 {l}" for l in plan["offsets"]] + ["send 10 M218", "send 20 M503", "sleep 1"]
    n = 0
    for l in replay_home(plan["homes"], last) if last is not None else []:
        if l:
            steps.append(f"send 240 {l}")
        else:
            steps += ["send 60 M400", "idle 0.5 120", f"note homed {n}", "send 10 M114", "sleep 0.5"]
            n += 1
    raw, _, _ = board.go("", steps, eeprom, events)
    ev = read_events(events)
    r = judge.Run(board.m, board.s, ev, raw, plan)
    if two:
        said = [e["line"] for e in ev if e["kind"] == "serial" and e.get("dir") == "out"]
        far = next((dict(re.findall(r"([XYZ])\s*(-?[\d.]+)", l)) for l in said if re.search(r"M218 T1\b", l)), None)
        old = next((re.findall(r"(-?[\d.]+),(-?[\d.]+)", l) for l in said if "otend offsets" in l), None)  # "Hotend offsets: 0.00,0.00 35.00,0.00"
        far = far or old and len(old) > 1 and dict(zip("XY", old[1]))
        if not far:
            raise SimError("the file uses T1, but the firmware does not say how far the second nozzle is away (M218)")
        plan["offset"] = {a: -float(far.get(a, 0)) for a in "XYZ"}  # Marlin: the carriage goes that much less
    res = {a: {} for a in "XYZ"}
    for k in range(n):
        t = mark_time(ev, f"homed {k}")
        said = next((judge.position(e["line"]) for e in ev if t is not None and e["t"] >= t and e["kind"] == "serial" and e.get("dir") == "out" and judge.position(e["line"])), None)
        for a in "XYZ":
            real = r.pos_at(a, t or 0) - plan["homes"][k]["tool"] * plan["offset"][a]
            res[a][k] = "it never said where it is after G28" if not said else said[a] if r.near(a, real, said[a]) else f"after G28 the firmware says {said[a]:.2f}, really at {real:.2f}"
    return res


def eeprom_from(t):
    """[eeprom] of a machine file: size, fill (255, never written) and set = { ADDRESS = "hex bytes" }, where "00*32" is 32 times the same."""
    b = bytearray([t.get("fill", 255)]) * t["size"]
    for at, text in t["set"].items():
        v = b"".join(bytes.fromhex(x.split("*")[0]) * int((x.split("*") + ["1"])[1]) for x in text.split())
        if int(at) + len(v) > len(b):
            raise SimError(f"[eeprom] {at}: outside its {len(b)} bytes")
        b[int(at):int(at) + len(v)] = v
    return bytes(b)


def run(machine, firmware, config, gcode, scenario, out):
    m, out = machine, Path(out)
    if not BIN.is_file():
        raise SimError("sim/bin/avrsim is missing: run build/build-sim.sh WORKDIR")
    fws = m["firmware"]
    fw = firmware or fws["default"]
    entry = fws.get(fw)
    entry = entry if isinstance(entry, dict) else {"file": entry or fw}
    path = find_file(entry["file"])
    for a, h in entry.get("home", {}).items():  # this firmware calls the place of the switch by another number: move the ruler, not the machine
        x = m["axes"][a]
        d, x["home"] = h - x.get("home", 0.0), h
        x["travel"], x["start"] = [q + d for q in x["travel"]], x["start"] + d
        for w in m["switches"].values():
            if w["axis"] == a and "probe" not in w:
                w["at"] += d
    for w in m["switches"].values() if "probe_trip" in entry else []:  # the height at which this firmware's settings expect the probe to trip
        if "probe" in w:
            w["at"] = entry["probe_trip"]
    m["counts"], m["reads_off"] = entry.get("counts", {}), entry.get("reads_off", {})  # known differences, see sim/judge.py: near()
    ee = config or entry.get("eeprom", m.get("eeprom"))  # for these boards the "config" is the EEPROM content
    v = {"x_switch": m.get("x_switch", "x_min"), "nozzle_c": float(m.get("test_nozzle", 200)), "bed_c": float(m.get("test_bed", 60)), **scenario.get("vars", {}), **m.get("vars", {})}
    front = scenario.get("front") or m["print_from"]
    if front == "sd" and "sd" not in m or "sd" in scenario.get("needs", []) and "sd" not in m:
        raise SimError(f"{m['name']} has no card reader")
    s3g = m["serial"].get("speaks") == "s3g"
    for need in scenario.get("needs", []):
        if need.startswith("nozzle") and need not in m["heaters"]:
            raise SimError(f"{m['name']} has no {need}")
    nozzles = len(nozzle_names(m))
    with tempfile.TemporaryDirectory(prefix="avrsim-", dir=out) as td:
        td = Path(td)
        gp = find_file(gcode) if gcode else ROOT / "scenarios" / "gcode" / scenario.get("gcode", "small.gco")
        body, x3g = gp.read_bytes(), None
        if gp.suffix.lower() in (".x3g", ".s3g") or b"\0" in body:
            if gp.suffix.lower() not in (".x3g", ".s3g") and body[0] not in SIZE:
                raise SimError(f"{gp.name} is a binary file, not G-code" + (" (binary G-code: turn 'Supports binary G-code' off in PrusaSlicer)" if body[:4] == b"GCDE" else ""))
            if m.get("sd", {}).get("file") != "x3g":
                raise SimError(f"{gp.name} is an .x3g file; {m['name']} reads G-code")
            data = body
            text, ends = from_x3g(data, spms(m), {a: m["axes"][a].get("home", 0.0) for a in "XYZ"})
            x3g, body = (data, ends), text.encode()
        body = body.decode("latin-1").replace("{NOZZLE}", f"{v['nozzle_c']:g}").replace("{BED}", f"{v['bed_c']:g}")
        if "bed" not in m["heaters"]:
            body = "".join(l for l in body.splitlines(True) if not re.match(r"M1[49]0\b", l))
        if scenario.get("cut_last_newline"):
            body = body.rstrip("\r\n")
        plan = gcode_plan(body, nozzles, s3g)
        prints = any(s == "start-print" for s in scenario["steps"])
        if prints and not plan["does"]:
            raise SimError(f"{gp.name}: no move, no G28 and no temperature in it, so there is nothing to print or to judge")
        eeprom = None
        if isinstance(ee, dict):
            eeprom = eeprom_from(ee)
        elif ee and ee != "blank":
            f = find_config(ee)
            eeprom = f.read_bytes() if f.suffix.lower() == ".bin" else hexbin(f)
        run1 = Board(m, scenario, path, front, v, td / "1")
        run1.x3g = x3g
        steps = expand(scenario["steps"], m, v, front)
        if scenario.get("live"):  # the caller talks to avrsim itself, on stdin and stdout
            return run1.go(body, steps, eeprom, out / "events.jsonl", live=True)
        t0 = time.time()
        raw, log, stored = run1.go(body, steps, eeprom, out / "events.jsonl")
        if stored:  # what the firmware has stored; give it to the next run with --config
            (out / "eeprom.hex").write_text(tohex(stored))
        if prints and "last-line" in scenario["checks"] and not raw["halted"]:
            # Two things only the firmware can answer, each asked in a run of its own so that the print itself stays as it is.
            last = max((k for k, _, _ in plan["place"].values() if k not in ("abs", "start")), default=None)
            if last is not None and s3g:  # its "G28" is what sim/x3g.py makes of it: it ends at the stored home place and leaves the other axes alone
                h = plan["after_home"] = {a: {} for a in "XYZ"}
                for k, g in enumerate(plan["homes"]):
                    for a in "XYZ":
                        kind, at, _ = g["before"][a]
                        h[a][k] = m["axes"][a].get("home", 0.0) if a in g["line"][3:] or not set("XYZ") & set(g["line"][3:]) else at + h[a].get(kind, 0.0)
            elif not s3g and (last is not None or max(plan["tools"]) > 0):
                plan["after_home"] = after_home(Board(m, scenario, path, "usb", v, td / "2"), plan, last, eeprom, out / "events-after-home.jsonl")
            if s3g and max(plan["tools"]) > 0:  # Sailfish: the carriage goes that many steps further, a number in its settings (EepromMap.hh, Steppers.cc)
                at, ideal = m["nozzle_offset"]["eeprom"], m["nozzle_offset"]["small_from"]
                x, y = (int.from_bytes(stored[at + k:at + k + 4], "little", signed=True) for k in (0, 4))
                if abs(x) <= 4 * int(m["axes"]["X"]["steps_per_mm"]):
                    x, y = ideal - x, -y
                plan["offset"] = {"X": x / m["axes"]["X"]["steps_per_mm"], "Y": y / m["axes"]["Y"]["steps_per_mm"], "Z": 0.0}
            r = judge.Run(m, scenario, [], raw, plan)
            if not all(r.fed(k, raw["axes"][x]["from_mark_mm"]) for k, x in enumerate(r.extruders())):
                off = entry.get("pressure_off", {"gcode": "M900 K0"})  # how this firmware's pressure control is switched off
                e2, b2, s2 = eeprom, body, steps
                if "eeprom" in off:
                    e2 = bytearray(stored)
                    for a, x in off["eeprom"].items():
                        e2[int(a, 0)] = x
                else:
                    s2 = [q for s in steps for q in ([f"send 10 {off['gcode']}", s] if s == "mark" else [s])]
                    b2 = re.sub(r"(?mi)^\s*M900\b[^;\r\n]*", off["gcode"], body)
                run3 = Board(m, scenario, path, front, v, td / "3")
                run3.x3g = x3g
                raw2, _, _ = run3.go(b2, s2, e2, out / "events-pressure-off.jsonl")
                plan["e_pressure_off"] = {x: raw2["axes"][x]["from_mark_mm"] for x in r.extruders()}
        wall = time.time() - t0
    if log.strip():
        (out / "simulator.log").write_text(log[-20000:])
    total, read = plan["lines"], None
    if front == "sd" and prints:
        first, size = run1.where
        blocks = {b - first for b in raw["sd_blocks"] if first <= b < first + (size + 511) // 512}
        n = 0
        while n in blocks:
            n += 1
        if x3g:
            total = len(run1.ends)
        code = lambda t: sum(1 for l in t.splitlines() if l.split(";")[0].strip())
        read = total if n * 512 >= size else sum(x <= n * 512 for x in run1.ends) if run1.ends else max(0, code(body[:n * 512]) - 1)
    elif prints:
        read = raw["acked"]
    else:
        total = None
    for h, t in (("nozzle_c", "nozzle"), ("bed_c", "bed")):
        scenario["checks"] = [k.replace("{card_file}", "t.x3g" if m.get("sd", {}).get("file") == "x3g" else "T.GCO").replace("{" + h + "}", f"{v[h]:g}") for k in scenario["checks"]]
    info = {"machine": m["name"], "firmware": fw, "firmware_file": path.name, "scenario": scenario["name"], "engine": "avr", "level": entry.get("level", m.get("level", "A")),
            "printed_from": front, "seconds_to_run": round(wall, 1)}
    return judge.judge(m, scenario, out, raw, plan, info, read, total)
