"""x3g.py - MakerBot's binary .x3g print file, for the machines that read nothing else (MightyBoard).
from_x3g() reads one and says as text what it does, for the judge; the file itself goes on the card as it is.
to_x3g() turns a G-code file into one. It is small: straight moves, G28, G90-G92, temperatures, fan, M84, M221, G4, T0 and T1; anything else is refused, not skipped.
A real print is better given as the .x3g that your slicer or GPX makes.
Command layout from the public Sailfish source (Commands.hh, Command.cc).
G28 becomes: X and Y to the far end, Z to the nozzle, recall the stored home place. Filament forward is a negative A step count, as the firmware expects."""
import re, struct
from common import SimError

# what may be left out of the .x3g without changing the print: chatter, speeds, settings of other firmwares
HARMLESS = set("G21 M17 M73 M75 M76 M77 M105 M110 M114 M115 M117 M118 M201 M203 M204 M205 M220 M302 M400 M413 M500 M501 M503 M900".split())
# bytes after the command byte. Two carry a text that ends with a 0; the tool command says its own length.
SIZE = {131: 7, 132: 7, 133: 4, 134: 1, 135: 5, 137: 1, 139: 24, 140: 20, 141: 5, 142: 25, 143: 1, 144: 1, 145: 2, 146: 5, 147: 5, 148: 4, 149: 4, 150: 2, 151: 1, 152: 1, 153: 4, 154: 1, 155: 31, 156: 1, 157: 20, 158: 4}


def from_x3g(data, spm, home):
    """returns (one line of text per command, [end offset of each command]). spm: steps per mm of X, Y, Z and the two filament motors; home: the stored home place, mm.
    The text is G-code with A and B = filament for nozzle 1 and 2 by a distance, G92 with an H = the stored home place,
    and G1 with an H = done even if no number in it changes: after T1 the distance between the nozzles is still added, and GPX writes such a move."""
    lines, ends, i = [], [], 0
    pos, fil = [0, 0, 0], [0, 0]

    def move(p, rel):
        for k in range(3):
            pos[k] = pos[k] + p[k] if rel >> k & 1 else p[k]
        s = "G1 H1 " + " ".join(f"{a}{pos[k] / spm[k]:.5f}" for k, a in enumerate("XYZ"))
        for k in range(2):
            d = p[3 + k] if rel >> 3 + k & 1 else p[3 + k] - fil[k]
            fil[k] += d
            s += f" {'AB'[k]}{-d / spm[3 + k]:.5f}" if d else ""  # forward is a negative count
        return s

    while i < len(data):
        c, at = data[i], i
        n = SIZE.get(c)
        if c == 136 and i + 3 < len(data):
            n = 3 + data[i + 3]
        if n is None:
            raise SimError(f"not an .x3g file, or a damaged one: byte {at} is {c}, which is no print command" + (" (cut off)" if c == 136 else ""))
        i += 1 + n
        if c in (149, 153):
            i = data.find(b"\0", i) + 1 or len(data) + 1
        if i > len(data):
            raise SimError(f"the .x3g file ends in the middle of a command (command {c} at byte {at} of {len(data)})")
        b, s = data[at + 1:i], f"X3G {c}"
        if c == 139:
            s = move(struct.unpack_from("<5i", b), 0)
        elif c in (142, 155):
            s = move(struct.unpack_from("<5i", b), b[24])
            if c == 155 and struct.unpack_from("<f", b, 25)[0] == 0:
                s = "X3G 155"  # Sailfish skips one whose length is given as 0
        elif c == 140:
            p = struct.unpack_from("<5i", b)
            pos[:], fil[:] = p[:3], p[3:]
            s = "G92 " + " ".join(f"{a}{pos[k] / spm[k]:.5f}" for k, a in enumerate("XYZ"))
        elif c in (131, 132):
            s = "G28 " + " ".join(a for k, a in enumerate("XYZ") if b[0] >> k & 1) if b[0] & 7 else s
        elif c == 144 and b[0] & 7:
            on = [k for k in range(3) if b[0] >> k & 1]
            for k in on:
                pos[k] = round(home["XYZ"[k]] * spm[k])
            s = "G92 H1 " + " ".join(f"{'XYZ'[k]}{home['XYZ'[k]]:.5f}" for k in on)
        elif c == 134:
            s = f"T{b[0]}"
        elif c == 136 and b[1] in (3, 31) and len(b) >= 5:
            s = (f"M104 T{b[0]} S" if b[1] == 3 else "M140 S") + str(struct.unpack_from("<h", b, 3)[0])
        elif c == 136 and b[1] == 13 and len(b) >= 4:
            s = "M106 S255" if b[3] else "M107"
        elif c == 137:
            axes = "".join(f" {a}" for k, a in enumerate("XYZ") if b[0] >> k & 1) + (" E" if b[0] >> 3 & 3 else "")
            s = ("M17" if b[0] & 0x80 else "M84") + axes if axes else s
        lines.append(s)
        ends.append(i)
    return "\n".join(lines) + "\n", ends


def to_x3g(text, spm, nozzles=1, xy_feed=2500, z_feed=1100):
    """returns (bytes, [end offset of each code line]). spm as from_x3g"""
    spm = dict(zip("XYZAB", spm))
    out, ends = bytearray(), []
    pos, e, rest, feed = {"X": 0.0, "Y": 0.0, "Z": 0.0}, 0.0, 0.0, 1500.0  # rest: the part of a filament step not yet sent
    absolute, eabs, tool, flow = True, True, 0, [1.0, 1.0]
    cannot = {}

    def cmd(code, fmt="", *a):
        out.extend(struct.pack("<B" + fmt, code, *a))

    steps = lambda a: round(pos[a] * spm[a])
    cmd(157, "BBBIHHIIB", 1, 0, 0, 0, 0xB015, 0, 0, 0, 0)       # stream version
    cmd(153, "I", 0), out.extend(b"sim\0")                   # build starts
    for raw in text.splitlines():
        s = raw.split(";")[0].strip().upper()
        if not s:
            continue
        m = re.match(r"([GMT])(\d+)\s*(.*)", s)
        code = m[1] + m[2] if m else ""
        w = {k: float(v) for k, v in re.findall(r"([A-Z])\s*(-?\d*\.?\d+)", m[3])} if m else {}
        t = int(w.get("T", tool))
        if t >= nozzles or m and m[1] == "T" and int(m[2]) >= nozzles:
            raise SimError(f"the file uses a nozzle this machine does not have: {s}")
        if code in ("G0", "G1"):
            old, eo = dict(pos), e
            for a in "XYZ":
                if a in w:
                    pos[a] = w[a] if absolute else pos[a] + w[a]
            if "E" in w:
                e = w["E"] if eabs and absolute else e + w["E"]
            feed = w.get("F", feed)
            rest += (e - eo) * flow[tool] * spm["AB"[tool]]
            a = -round(rest)
            rest += a
            d = sum((pos[k] - old[k]) ** 2 for k in "XYZ") ** 0.5 or abs(e - eo)
            if d > 0:
                n = max([abs(round((pos[k] - old[k]) * spm[k])) for k in "XYZ"] + [abs(a)])
                t = d / (feed / 60)
                cmd(155, "iiiiiiBfh", steps("X"), steps("Y"), steps("Z"), *((a, 0) if tool == 0 else (0, a)), max(1, round(n / t)), 0x18, d, min(32767, round(feed / 60 * 64)))
        elif code == "G28":
            which = [a for a in "XYZ" if a in s[3:]] or list("XYZ")
            xy = sum(1 << "XY".index(a) for a in which if a != "Z")
            if xy:
                cmd(132, "BIH", xy, round(1e6 / (xy_feed / 60 * spm["X"])), 20)
            if "Z" in which:
                cmd(131, "BIH", 4, round(1e6 / (z_feed / 60 * spm["Z"])), 20)
            cmd(144, "B", xy | (4 if "Z" in which else 0))
            for a in which:
                pos[a] = to_x3g.home[a]
        elif code == "G92":
            for a in "XYZ":
                pos[a] = w.get(a, pos[a])
            e = w.get("E", e)
            if set(w) & set("XYZ"):
                cmd(140, "iiiii", steps("X"), steps("Y"), steps("Z"), 0, 0)
        elif code == "G90":
            absolute = True
        elif code == "G91":
            absolute = False
        elif code in ("M82", "M83"):
            eabs = code == "M82"
        elif code in ("M104", "M109"):
            cmd(136, "BBBh", t, 3, 2, int(w.get("S", w.get("R", 0))))
            if code == "M109":
                cmd(135, "BHH", t, 100, 1200)
        elif code in ("M140", "M190"):
            cmd(136, "BBBh", 0, 31, 2, int(w.get("S", w.get("R", 0))))
            if code == "M190":
                cmd(141, "BHH", 0, 100, 3600)
        elif code in ("M106", "M107"):
            cmd(136, "BBBB", 0, 13, 1, int(code == "M106" and w.get("S", 255) > 0))
        elif code in ("M84", "M18"):
            if "S" not in w:  # with S it sets a waiting time, which .x3g does not have
                cmd(137, "B", sum(v for a, v in zip("XYZE", (1, 2, 4, 24)) if a in m[3]) or 0x1F)
        elif m and m[1] == "T":
            rest, tool = 0.0, int(m[2])
            cmd(134, "B", tool)
        elif code == "M221":
            flow[t] = w.get("S", 100.0) / 100
        elif code == "G4":
            cmd(133, "I", round(w.get("P", 1000 * w.get("S", 0))))
        elif code not in HARMLESS:
            cannot[code or s[:20]] = 1
        ends.append(len(out))
    if cannot:
        raise SimError("this machine reads .x3g, and the small converter here cannot turn into it: " + ", ".join(cannot) + ". Make the .x3g with your slicer or GPX and give that")
    cmd(154, "B", 0)                                          # build ends
    return bytes(out), ends


to_x3g.home = {"X": 0.0, "Y": 0.0, "Z": 0.0}
