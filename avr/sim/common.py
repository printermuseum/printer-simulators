"""common.py - what every engine shares: machine files, scenarios, the G-code reader, the card image, the judge.

Formats (the contract of all fw-sim lanes)
  events.jsonl  one JSON object a line: {"t": seconds, "kind": "axis|heater|endstop|motor|fan|screen|serial|fault|end|note", ...}
  summary.json  see judge() at the end of this file
"""
import json, os, re, struct, tomllib
from pathlib import Path
from ownpart import Part

ROOT = Path(__file__).resolve().parent.parent
FILES = [ROOT / "firmware"]  # where firmware files are looked for


class SimError(Exception):
    pass


def find_file(name):
    for p in [Path(name)] + [d / name for d in FILES]:
        if p.is_file():
            return p
    raise SimError(f"file not found: {name} (looked here and in {FILES[0]}). Run ./fetch.sh or build/build-marlin.sh first, see README.md")


def find_config(name):
    """--config: an EEPROM file (.hex, or .bin as avrdude reads it), or a folder with one in it, such as the --out folder of an earlier run"""
    p = Path(name)
    if not p.is_dir():
        return find_file(name)
    q = [p / n for n in ("eeprom.hex", "eeprom.bin", "eeprom.eep") if (p / n).is_file()] or sorted(f for f in p.iterdir() if f.is_file() and re.search(r"eep?rom.*\.(hex|bin|eep)$|\.eep$", f.name, re.I))
    if len(q) == 1 or q and q[0].name.startswith("eeprom."):
        return q[0]
    raise SimError(f"--config {name}: " + ("more than one EEPROM file: " + ", ".join(f.name for f in q) if q else "no EEPROM file in this folder (eeprom.hex or eeprom.bin). "
                   "These boards have no other settings outside the firmware; Marlin's Configuration.h must first be built into a .hex, then --firmware FILE.hex"))


def load_machine(name):
    p = Path(name)
    p = p if p.suffix == ".toml" else ROOT / "machines" / f"{name}.toml"
    if not p.is_file():
        raise SimError(f"no machine {name}; there are: " + ", ".join(sorted(q.stem for q in (ROOT / "machines").glob("*.toml"))))
    m = tomllib.loads(p.read_text())
    if "base" in m:  # a machine that is another one with a few things changed; [firmware] is never inherited
        b = load_machine(str(p.parent / (m["base"] + ".toml")))
        b.pop("name", None), b.pop("firmware", None)
        m = merge(b, m)
    m.setdefault("name", p.stem)
    return m


def merge(a, b):
    """b over a; a value of "none" in b takes the thing away"""
    o = dict(a)
    for k, v in b.items():
        if v == "none":
            o.pop(k, None)
        else:
            o[k] = merge(o[k], v) if isinstance(v, dict) and isinstance(o.get(k), dict) else v
    return o


def load_scenario(name):
    p = Path(name) if name.endswith(".toml") else ROOT / "scenarios" / f"{name}.toml"
    if not p.is_file():
        raise SimError(f"no scenario {name}; there are: " + ", ".join(sorted(q.stem for q in (ROOT / "scenarios").glob("*.toml"))))
    s = tomllib.loads(p.read_text())
    s["name"] = name
    return s


# ---------------------------------------------------------------- G-code
NOT_FOLLOWED = set("G5 G10 G11 G12 G27 G53 G54 G55 G56 G57 G58 G59 G60 G61 M0 M1 M25 M92 M125 M163 M164 M165 M166 M200 M206 M226 M290 M428 M600 M605".split())  # they change where a print ends or how much it feeds


def print_seconds(text):
    """About how long a print file takes: way over speed for every move, plus its waits (G4) and 10 s for each G28, G29 and tool change. Speeds asked for, not reached,
    so the truth is somewhat longer. Only for the time a run may take before it counts as stuck."""
    p, f, sec, rel, erel, unit = dict.fromkeys("XYZE", 0.0), 1500.0, 0.0, False, False, 1.0
    for raw in text.splitlines():
        s = raw.split(";")[0].strip().upper()
        m = re.match(r"(?:N\d+\s*)?([GMT])(\d+)(?!\.)\s*(.*)", s)
        if not m:
            continue
        code, w = m[1] + str(int(m[2])), {k: float(v) for k, v in re.findall(r"([A-Z])\s*(-?\d+\.?\d*|-?\.\d+)", m[3])}
        if code in ("G0", "G1", "G2", "G3"):
            if w.get("F", 0) > 0:
                f = w["F"] * unit
            d = {k: w[k] * unit if (erel if k == "E" else rel) else w[k] * unit - p[k] for k in p if k in w}
            for k in d:
                p[k] += d[k]
            way = sum(d.get(k, 0) ** 2 for k in "XYZ") ** 0.5
            if code in ("G2", "G3"):  # at most a full circle
                way = max(way, 6.3 * (w.get("I", 0) ** 2 + w.get("J", 0) ** 2) ** 0.5 * unit, 6.3 * abs(w.get("R", 0)) * unit)
            sec += (way or abs(d.get("E", 0))) / f * 60
            if d.get("Z"):
                sec += abs(d["Z"]) / 5  # Z is slower than asked on most machines
        elif code == "G4":
            sec += w.get("S", 0) + w.get("P", 0) / 1000
        elif code in ("G28", "G29") or code[0] == "T":
            sec += 10
        elif code in ("G90", "G91"):
            rel = erel = code == "G91"
        elif code in ("M82", "M83"):
            erel = code == "M83"
        elif code in ("G20", "G21"):
            unit = 25.4 if code == "G20" else 1.0
        elif code == "G92":
            p.update({k: w[k] * unit for k in p if k in w})
    return sec


def gcode_plan(text, nozzles=1, s3g=False):
    """Follows a print file and says what must be true at its end: place of each axis, filament per nozzle, heater targets, fan, motors.
    A place is (from, mm, n). from = "abs": a place on the machine, in the firmware's numbers; "start": counted from where the axis stood when the print began (never homed);
    0, 1, ...: counted from where that G28 of the file (the first is 0) leaves the axis. That need not be the switch: some firmwares go a bit away from it, lift Z, or put the
    probe over the middle of the plate. Only the firmware can tell, so it is asked: replay_home() makes the lines for that.
    n: how many times the distance between the nozzles comes on top. Marlin moves nozzle 2 to where nozzle 1 stood as soon as it reads T1; Sailfish (s3g) only with the next move,
    which there always names all axes. The distance itself is asked from the firmware (M218) or read from its settings, see engines/avr.py.
    s3g: also takes A and B, filament for nozzle 1 and 2 by a distance, as x3g.from_x3g() writes them."""
    place = {a: ("start", 0.0, 0) for a in "XYZ"}   # where the axis is
    zero = {a: ("start", 0.0, 0) for a in "XYZ"}    # where the file's 0 is
    e = fan = 0.0
    tool, fed, flow = 0, [0.0] * nozzles, [1.0] * nozzles
    flow_moves = [0] * nozzles  # moves with another flow than 100 %
    tools, ignored = {0}, set()
    fan_run = 0.0  # the highest fan speed at which filament was fed
    absolute = eabs = True  # eabs: what M82/M83 said last. A file that says M83 means it until it says M82
    g90_after_m83 = False   # but newer Marlins (2.x) take G90 as M82 too, and then print hardly any filament
    unit = 1.0
    heat = ["nozzle"] + [f"nozzle{k + 1}" for k in range(1, nozzles)]
    end = {**{h: None for h in heat}, "bed": None, "fan": None}
    off, off_line = set(), ""  # motors the file has switched off and not moved since
    homes, setup, offsets, lines, does = [], [], [], 0, 0
    part, wrong_e = Part(), False  # wrong_e: G90 after M83, no M83 again

    def feed(t, mm):
        nonlocal fan_run
        if mm > 0:
            fan_run = max(fan_run, fan)
        if mm and flow[t] != 1:
            flow_moves[t] += 1
        fed[t] += mm * flow[t]

    for raw in text.splitlines():
        s = raw.split(";")[0].strip().upper()
        if not s:
            continue
        lines += 1
        s = re.sub(r"^N\d+\s*", "", s).split("*")[0].strip()
        m = re.match(r"([GMT])(\d+)(\.\d+)?\s*(.*)", s)
        if not m:
            continue
        code = m[1] + str(int(m[2]))
        if code in ("M117", "M118", "M23", "M28"):
            continue
        w = {k: (float(v) if v not in ("", "-", ".") else None) for k, v in re.findall(r"([A-Z])\s*(-?\d*\.?\d*)", m[4])}
        t = tool if w.get("T") is None else int(w["T"])  # M104 T1: another nozzle than the one in use
        does += code in ("G0", "G1", "G2", "G3", "G28", "M104", "M109", "M140", "M190", "M106")
        if code in ("G0", "G1", "G2", "G3"):
            was = {a: place[a][1] for a in "XYZ"}
            before, fed_before = dict(place), sum(fed)
            moves = not s3g or "H" in w or not absolute or any(w.get(a) is not None and zero[a][1] + w[a] * unit != was[a] for a in "XYZ") or any(w.get(a) for a in "ABE")  # to_x3g() writes no move of length 0
            for a in "XYZ" if moves else "":
                if w.get(a) is not None:
                    f, at, n = zero[a] if absolute else place[a]
                    place[a] = (f, at + w[a] * unit, n + tool if absolute else n)
                    off.discard(a)
                elif s3g:
                    place[a] = (*place[a][:2], zero[a][2] + tool)
            if w.get("E") is not None:
                v = w["E"] * unit
                n = v if eabs and absolute else e + v
                feed(tool, n - e)
                e = n
                off.discard("E")
            for k, a in enumerate("AB"[:nozzles] if s3g else ""):
                if w.get(a):
                    feed(k, w[a])
                    off.discard("E")
            g90_after_m83 |= wrong_e and sum(fed) > fed_before
            part.move(s, code, w, unit, before, place, sum(fed) - fed_before)
        elif m[1] == "T":
            if int(m[2]) >= nozzles:  # Marlin: "Invalid extruder", and it goes on with the nozzle in use
                ignored.add(code)
                continue
            if not s3g:
                place = {a: (f, at, n + int(m[2]) - tool) for a, (f, at, n) in place.items()}
            tool = int(m[2])
            tools.add(tool)
        elif code == "G28":
            which = [a for a in "XYZ" if a in w] or list("XYZ")
            homes.append({"line": s, "before": dict(place), "setup": setup, "tool": tool})
            setup = []
            for a in which:
                zero[a] = ("abs", 0.0, 0)
                off.discard(a)
            for a in "XYZ":  # homing X or Y may lift Z
                if a in which or a == "Z" and place[a][0] != "start":
                    place[a] = (len(homes) - 1, 0.0, 0 if s3g else tool)
        elif code == "M218":
            offsets.append(s)
        elif code in ("G29", "M206", "M211", "M420", "M428", "M851"):  # what can change where a G28 ends
            setup.append(s)
        elif code == "G90":
            absolute = True
            wrong_e = not eabs
        elif code == "G91":
            absolute = wrong_e = False
        elif code == "M82":
            eabs, wrong_e = True, False
        elif code == "M83":
            eabs = wrong_e = False
        elif code == "G20":
            unit = 25.4
        elif code == "G21":
            unit = 1.0
        elif code == "G92":
            for a in "XYZ":
                if w.get(a) is not None:
                    zero[a] = (place[a][0], place[a][1] - w[a] * unit, place[a][2] - (0 if "H" in w and s3g else tool))  # H: the stored home place (x3g.py)
            if w.get("E") is not None:
                e = w["E"] * unit
        elif code in ("M104", "M109") and (w.get("S") is not None or w.get("R") is not None):
            if t < nozzles:
                end[heat[t]] = w.get("S") if w.get("S") is not None else w.get("R")
            else:
                ignored.add(f"{code} T{t}")
        elif code in ("M140", "M190") and (w.get("S") is not None or w.get("R") is not None):
            end["bed"] = w.get("S") if w.get("S") is not None else w.get("R")
        elif code == "M106" and not w.get("P"):
            fan = end["fan"] = w["S"] if w.get("S") is not None else 255.0
        elif code == "M107" and not w.get("P"):
            fan = end["fan"] = 0.0
        elif code == "M221" and w.get("S") is not None:
            if t < nozzles:
                flow[t] = w["S"] / 100
        elif code in ("M84", "M18") and w.get("S") is None:  # with S it only sets after how long a rest they go off
            off |= {a for a in "XYZE" if a in w} or set("XYZE")
            off_line = s
        elif code == "M17":
            off -= {a for a in "XYZE" if a in w} or set("XYZE")
    for x in re.finditer(r"(?m)^\s*(?:N\d+\s*)?([GM])0*(\d+)\b([^;\n]*)", text.upper()):
        if x[1] + x[2] in NOT_FOLLOWED and not re.fullmatch(r"M200\s*[DS]0\s*", x[1] + x[2] + x[3]):
            ignored.add(x[1] + x[2] + " (not followed)")
    return {"place": place, "homes": homes, "e": fed, "flow_moves": flow_moves, "fan_run": fan_run, "g90_after_m83": g90_after_m83, "lines": lines, "end": end, "off": off, "off_line": off_line,
            "tool": tool, "tools": tools, "offsets": offsets, "offset": {a: 0.0 for a in "XYZ"}, "ignored": sorted(ignored), "does": does, "own_part": (part.hits, part.first)}


def replay_home(homes, last):
    """The lines that bring the head to where it stood before each G28 of the file up to number `last`, and home it the same way: without heat, filament and the print itself.
    None = here the host asks for the place (M114)."""
    out, tool = ["G21"], 0
    for h in homes[: last + 1]:
        if h["tool"] != tool:
            tool = h["tool"]
            out.append(f"T{tool}")
        out += h["setup"]
        for axes, f in (("Z", 300), ("XY", 3000)):
            for a in axes:
                kind, at, _ = h["before"][a]
                if kind == "abs":
                    out += ["G90", f"G1 {a}{at:.3f} F{f}"]
                elif at:  # counted from the start or from the G28 before
                    out += ["G91", f"G1 {a}{at:.3f} F{f}"]
        out += ["G90", h["line"], None]
    return out


# ---------------------------------------------------------------- card
def make_card(path, files, mb=32):
    """A FAT16 card image with the given files ({"T.GCO": bytes}) in the top folder. Returns {name: (first block, size)}."""
    spc, reserved, nfat, nroot = 4, 4, 2, 512
    total = mb * 2048
    fatsz = (total // spc * 2 + 511) // 512 + 1
    root = reserved + nfat * fatsz
    data = root + nroot * 32 // 512
    bs = bytearray(512)
    bs[0:11] = b"\xeb\x3c\x90MSDOS5.0"
    struct.pack_into("<HBHBHHBHHHII", bs, 11, 512, spc, reserved, nfat, nroot, 0, 0xF8, fatsz, 32, 64, 0, total)
    bs[36:62] = bytes([0x80, 0, 0x29]) + struct.pack("<I", 0x12345678) + b"SIMCARD    " + b"FAT16   "
    bs[510:512] = b"\x55\xaa"
    fat = bytearray(fatsz * 512)
    struct.pack_into("<HH", fat, 0, 0xFFF8, 0xFFFF)
    rootd = bytearray(nroot * 32)
    out, where, clus = {}, {}, 2
    i = 0
    for name, body in files.items():
        base, _, ext = name.upper().partition(".")
        n = max(1, (len(body) + spc * 512 - 1) // (spc * 512))
        for c in range(clus, clus + n):
            struct.pack_into("<H", fat, c * 2, c + 1 if c < clus + n - 1 else 0xFFFF)
        if name != name.upper():  # lower case letters need a long-name entry in front of the short one, as a PC writes it
            short, chk = base[:8].ljust(8).encode() + ext[:3].ljust(3).encode(), 0
            for b in short:
                chk = ((chk & 1) << 7 | chk >> 1) + b & 255
            u = (name.encode("utf-16-le") + b"\0\0").ljust(26, b"\xff")
            assert len(u) == 26
            rootd[i * 32:i * 32 + 32] = b"\x41" + u[:10] + b"\x0f\0" + bytes([chk]) + u[10:22] + b"\0\0" + u[22:]
            i += 1
        rootd[i * 32:i * 32 + 32] = base[:8].ljust(8).encode() + ext[:3].ljust(3).encode() + bytes([0x20]) + bytes(8) + struct.pack("<HHHHI", 0, 0x6000, 0x5821, clus, len(body))
        i += 1
        where[name] = (data + (clus - 2) * spc, len(body))
        out[data + (clus - 2) * spc] = body
        clus += n
    with open(path, "wb") as f:
        f.truncate(total * 512)
        f.write(bs)
        for k in range(nfat):
            f.seek((reserved + k * fatsz) * 512)
            f.write(fat)
        f.seek(root * 512)
        f.write(rootd)
        for blk, body in out.items():
            f.seek(blk * 512)
            f.write(body)
    return where


# ---------------------------------------------------------------- judge
def read_events(path):
    with open(path) as f:
        return [json.loads(x) for x in f if x.strip()]


def fw_temps(events):
    """Every temperature answer of the firmware: [(t, {"T": (now, target), "B": (now, target)})], for any Marlin and Sailfish-like text."""
    out = []
    for e in events:
        if e["kind"] == "serial" and e.get("dir") == "out" and ("T:" in e["line"] or "T0:" in e["line"]):
            d = {k: (float(a), float(b)) for k, a, b in re.findall(r"\b(T\d?|B):\s*(-?[\d.]+)\s*/\s*(-?[\d.]+)", e["line"])}
            if d:
                out.append((e["t"], d))
    return out


def said_error(events, since=0.0):
    for e in events:
        if e["kind"] == "serial" and e.get("dir") == "out" and e["t"] >= since:
            if re.search(r"\bError:|\b[Ff]ailed\b|halted|!! ", e["line"]) and not re.search(r"checksum|Line Number|EEPROM", e["line"]):
                return e
        if e["kind"] == "screen" and e["t"] >= since and re.search(r"fail|error|not heating|disconnect", " ".join(e.get("text", [])), re.I):
            return {"t": e["t"], "line": "on the screen: " + " / ".join(x.strip() for x in e["text"] if x.strip())}
        if e["kind"] == "fault" and e.get("what") == "firmware-stopped-itself" and e["t"] >= since:
            return {"t": e["t"], "line": "(processor stopped)"}
    return None


def mark_time(events, text="mark"):
    return next((e["t"] for e in events if e["kind"] == "note" and e.get("text", "").startswith(text)), None)
