"""One way to run every machine: steps of a scenario, a G-code host, events, summary and checks.
An engine gives a Backend; everything a firmware is judged on is read from the emulated hardware
(motor drivers, heater pins, heater temperature), not from what the firmware says about itself."""
import json, os, re, resource, shutil, sys, time, tomllib

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

class Backend:
    level = "D"; has_sd = False; nudge = 0; every = 0.25; ready = r"^ok"; fault_re = None; sd_name = "PRINT.GCO"
    def __init__(s, machine, firmware, config, out): s.m, s.fw, s.config, s.out = machine, firmware, config, out; s.lines = []
    def start(s, sd=None): ...
    def stop(s): ...
    def step(s): "let emulated time run a little"
    def now(s): return 0.0
    def send(s, b): ...
    def sample(s): return {}
    def fault(s, **k): raise NotImplementedError
    def screenshot(s, name): return None
    def note(s): return []
    # printing from the card, by the commands Marlin and Prusa's firmware both know; an engine may do it another way (knob, screen)
    def sd_start(s, r, st): r.line("M23 " + s.sd_name); r.line("M24")
    def sd_pause(s, r):
        if s.m.get("resume") != "M108": return r.line("M25")
        r.line("M25", wait=False); r.until(lambda: any("Send M108" in l for _, l in r.rx), 120, "the head to be parked")          # this kind says "ok" only when the pause is over
    def sd_resume(s, r):
        if s.m.get("resume") != "M108": return r.line("M24")
        # firmware that parks and asks: M108 for every "Send M108 to ..." (first it warms the nozzle again), then "Continue" for its purge question, until the head leaves its place
        asked = lambda: [l for _, l in r.rx if "Send M108" in l or "button PurgeMore" in l]; done = 0; p = dict(r.state["axes"]); end = r.t + 400
        r.line("M24", wait=False); r.run_for(5); r.ev("screen", text="5 s after M24: " + ("still parked" if all(abs(r.state["axes"][a] - p[a]) < 1 for a in "XYZ") else "it goes on"))
        while all(abs(r.state["axes"][a] - p[a]) < 1 for a in "XYZ"):
            if r.t > end: raise Failed("does not go on after M108")
            if len(asked()) > done: done = len(asked()); r.line("M876 S1" if "Purge" in asked()[-1] else "M108", wait=False)
            r.run_for(1)
    def sd_done(s, r): return any("Done printing file" in l for _, l in r.rx)
    def sd_lines(s, r): return r.total if s.sd_done(r) else 0        # the firmware says no more than "done"; the filament check counts what was really done

UNKNOWN = r'[Uu]nknown command|[MG] code unsupported|"(st|stat)":132\b|"f":\[\d+,132,'          # Marlin and Prusa; g2core's status 132 "unrecognized command"

class Failed(Exception): pass

class Runner:
    def __init__(s, be, sc, gcode, out):
        s.be, s.sc, s.gcode, s.out = be, sc, gcode, out
        s.f = open(os.path.join(out, "events.jsonl"), "w")
        s.checks, s.faults, s.marks = [], [], {}
        s.last, s.sent, s.acked, s.total, s.t = {}, 0, 0, 0, 0.0
        s.max, s.dutymax, s.first, s.hits, s.rx, s.maxpos, s.minpos = {}, {}, {}, [], [], {}, {}
        s.busy_t = 0; s.wall0 = time.time(); s.walllimit = float(os.environ.get("SIM_WALL", 900)); s.history = []
        s.still, s.stood, s.fanmax = {}, {}, {}; s.extra = {}; s.replies = 0; s.pos_fw = None; s.temp_ok = False; s.duty_since = {}
        s.seen = -9.0; s.nudges = 0; s.from_card = False; s.homing = False; s.reports = []; s.unknown = []; s.card_t = None
    def ev(s, kind, **k):
        e = {"t": round(s.t, 3), "kind": kind, **k}; s.f.write(json.dumps(e) + "\n"); s.f.flush(); return e
    # --- time -----------------------------------------------------------
    def tick(s, fresh=False):
        seen = s.replies, len(s.reports)
        s.be.step(); s.t = max(s.t, s.be.now()) if not getattr(s.be, "restarted", False) else s.t
        if time.time() - s.wall0 > s.walllimit: raise Failed(f"took longer than {s.walllimit:.0f} s on this computer")
        while s.be.lines:
            l = s.be.lines.pop(0); s.rx.append((s.t, l)); s.ev("serial", dir="out", line=l)
            if re.match(r"^ok\b", l) or (s.be.ack_re and re.search(s.be.ack_re, l)): s.replies += 1
            if "busy:" in l: s.busy_t = s.t
            if s.be.fault_re and re.search(s.be.fault_re, l) and not re.search(UNKNOWN, l): s.fail(l)
            m = re.match(r"^X:\s*(-?[\d.]+) Y:\s*(-?[\d.]+) Z:\s*(-?[\d.]+)", l)
            if m: s.pos_fw = dict(zip("XYZ", map(float, m.groups()))); s.reports += [s.t] if s.t not in s.reports else []
            if re.search(UNKNOWN, l): s.unknown += [l] if l not in s.unknown else []
        for n in s.be.note():
            if n.get("kind") == "fault": s.fail(n["text"])
            else: s.ev(**n)
        fresh = fresh or seen != (s.replies, len(s.reports))          # an answer: look at once, so a touch belongs to the G28 that made it
        if s.t - s.seen >= s.be.every or fresh or not getattr(s, 'state', None): s.seen = s.t; s.observe(s.be.sample())
    def fail(s, text):
        if text not in [f["text"] for f in s.faults]:
            s.faults.append({"t": round(s.t, 3), "text": text}); s.ev("fault", text=text)
            s.shot(f"fault-{len(s.faults)}")
    def observe(s, st):
        for a, mm in st.get("axes", {}).items():
            s.maxpos[a] = max(s.maxpos.get(a, mm), mm); s.minpos[a] = min(s.minpos.get(a, mm), mm)
            if abs(mm - s.last.get(("a", a), 1e9)) >= 0.05: s.last["a", a] = mm; s.ev("axis", axis=a, mm=round(mm, 3))
            if abs(mm - s.still.get(a, 1e9)) < .004: s.stood.setdefault(a, set()).add(round(mm, 2))
            s.still[a] = mm
        for h, d in st.get("heaters", {}).items():
            s.max[h] = max(s.max.get(h, -999), d["temp"]); s.dutymax[h] = max(s.dutymax.get(h, 0), d["duty"])
            on = d["duty"] > 0.001
            if abs(d["temp"] - s.last.get(("h", h), -999)) >= 1 or on != s.last.get(("hd", h)):
                s.last["h", h] = d["temp"]; s.last["hd", h] = on
                s.ev("heater", heater=h, temp=round(d["temp"], 1), duty=round(d["duty"], 3), on=on)
            s.last["ht", h] = d["temp"]
            if on: s.last["hon", h] = s.t
        for k, name in (("motors", "motor"), ("endstops", "endstop"), ("fans", "fan")):
            for a, v in st.get(k, {}).items():
                if v != s.last.get((k, a)): s.last[k, a] = v; s.ev(name, **{"axis" if k != "fans" else "fan": a, ("on" if k == "motors" else "closed" if k == "endstops" else "speed"): v})
        for f, v in st.get("fans", {}).items(): s.fanmax[f] = max(s.fanmax.get(f, 0), v)
        for h in st.get("hits", []):
            home = s.homing and s.be.m.get("home_touch", {}).get(h["axis"]) == h["end"]; s.hits.append((s.t, h, home)); s.ev("axis", axis=h["axis"], mm=h.get("mm"), hit=h["end"], text="axis touches the frame to home, as this printer does" if home else "axis is against the frame, motor skips")
        s.state = st
    def run_for(s, dt):
        e = s.t + dt
        while s.t < e: s.tick()
    def until(s, f, timeout, what):
        e = s.t + timeout
        while not f():
            if s.t > e: raise Failed(f"waited {timeout} s for {what}")
            s.tick()
    def shot(s, name):
        p = s.be.screenshot(os.path.join(s.out, name + ".png"))
        if p: s.ev("screen", file=os.path.basename(p))
    # --- host -----------------------------------------------------------
    def line(s, l, timeout=900, newline=True, wait=True):
        l = l.split(";")[0].strip()
        if not l: return
        if l == "M400" and s.be.m.get("no_m400"):          # firmware without "wait until the moves are done": watch the axes instead
            t0 = s.t; at = {}; since = s.t
            while s.t - since < 1 or (s.rx and s.rx[-1][1].startswith("T:") and s.t - s.rx[-1][0] < 2.5):          # a T: line every second = still warming up, the moves wait behind it
                if s.t - t0 > timeout + 600: raise Failed("the axes never came to rest")
                s.tick(True); now = (dict(s.state["axes"]), s.state.get("lost_steps")); since = since if now == at else s.t; at = now
            s.sent += 1; s.acked += 1; return
        n = s.replies; s.ev("serial", dir="in", line=l); s.sent += 1; s.homing = bool(re.match(r"G28\b", l))
        s.be.send(l.encode() + (b"\n" if newline else b""))
        if not wait: return
        t0 = s.t; s.busy_t = s.t; nf = len(s.faults); asked = t0; rx = first = len(s.rx)
        while s.replies <= n:
            if len(s.rx) != rx: rx = len(s.rx); asked = max(asked, s.t)
            if s.be.nudge and s.t - max(asked, s.busy_t) > s.be.nudge:     # what OctoPrint does after a lost 'ok'
                asked = s.t; s.nudges += 1; s.ev("serial", dir="in", line="M105", text=f"silence for {s.be.nudge} s after {l!r}: ask again"); s.be.send(b"M105\n")
            if len(s.faults) > nf: raise Failed("firmware stopped with a fault")
            if s.t - max(asked, s.busy_t) > 20 and (bad := next((x for _, x in s.rx[first:] if re.search(UNKNOWN, x)), None)):
                raise Failed(f"no 'ok' for {l!r}: the firmware answers {bad!r} and then nothing, so a program that waits for the 'ok' stops here")
            if s.t - max(t0, s.busy_t) > timeout: raise Failed(f"no 'ok' for {l!r}")
            s.tick()
        s.homing = False; s.acked += 1; s.be.quiet = True
    def temps(s): return {h[1]: v for h, v in s.last.items() if h[0] == "ht"}
    def wait_ready(s, timeout):
        up = lambda: any(re.search(s.be.ready, l) for _, l in s.rx) or s.nudges and any(re.search(r"ok T:", l) for _, l in s.rx)      # that "ok" can stick to the end of a cut-off line
        if s.be.nudge:                 # its "ready" line can get lost on the emulated USB plug: then ask, as after a lost 'ok'
            try: return s.until(up, 25, "")
            except Failed:
                if s.rx: s.nudges += 1; s.ev("serial", dir="in", line="M105", text="no 'ready' for 25 s: ask"); s.be.send(b"M105\n")
        s.until(up, timeout, "the firmware to start")
    # --- scenario steps ---------------------------------------------------
    def do(s, st):
        k = st["do"]
        if k == "boot": s.wait_ready(st.get("timeout", 60)); s.until(lambda: s.t - s.rx[-1][0] >= st.get("settle", 3), 120, "the start-up messages to end"); [s.line(l) for l in s.be.m.get("hello", [])]; s.shot("ready"); s.dutymax = {}
        elif k == "gcode":
            for l in st["lines"]: s.line(s.sub(l), st.get("timeout", 60), wait=st.get("wait", True))
        elif k == "home":
            for l in s.be.m.get("home", ["G28"]): s.line(l, st.get("timeout", 60))
        elif k == "wait": s.run_for(st["s"])
        elif k == "until_temp":
            h, v = st["heater"], st["above"]; s.until(lambda: s.temps()[h] >= v, st.get("timeout", 600), f"{h} at {v} C")
        elif k == "until_off":                           # "ok" can mean "in the queue": g2core switches off only when an earlier M109 is done
            s.until(lambda: all(v["duty"] < .001 for v in s.state["heaters"].values()), st.get("timeout", 300), "heaters off")
        elif k == "until_cool":
            s.until(lambda: all(v <= st["below"] for v in s.temps().values()), st.get("timeout", 3000), f"all below {st['below']} C")
        elif k == "until_fault": s.until(lambda: s.faults, st["timeout"], "the firmware to notice")
        elif k == "fault": s.marks.setdefault("fault", s.t); s.ev("fault", injected=True, text=", ".join(f"{a}={b}" for a, b in st.items() if a != "do")); s.be.fault(**{a: b for a, b in st.items() if a != "do"})
        elif k == "mark": s.tick(True); s.marks[st["name"]] = s.t; s.marks[st["name"] + ".pos"] = dict(s.state.get("axes", {}))
        elif k == "print": s.print_serial(st)
        elif k == "sd_print": s.print_sd(st)
        elif k == "any_print": s.print_sd(st) if s.be.has_sd else s.print_serial(st)
        elif k == "shot": s.shot(st["name"])
        else: raise SystemExit(f"unknown step {k}")
    def sub(s, l): return re.sub(r"\{(\w+)\}", lambda m: str(s.be.m["values"][m[1]]), l)
    def file_lines(s):
        t = open(s.gcode, newline="").read(); return [x for x in (l.split(";")[0].strip() for l in t.splitlines()) if x]
    def print_serial(s, st):
        ls = s.file_lines(); s.total = len(ls); s.sent = s.acked = 0; s.e_goal = e_sum(ls); s.e0 = s.state["axes"].get("E", 0); stop = st.get("pause_at")
        s.marks["print"] = s.t
        for i, l in enumerate(ls):
            if stop and i == int(len(ls) * stop):
                s.line("M400"); s.sent -= 1; s.acked -= 1; s.tick(True); s.marks["pause"] = s.t; s.marks["pause.pos"] = dict(s.state["axes"]); s.marks["pause.temp"] = s.temps()
                s.run_for(st.get("pause_s", 60)); s.tick(True); s.marks["resume"] = s.t; s.marks["resume.pos"] = dict(s.state["axes"]); s.marks["resume.temp"] = s.temps()
            s.line(l, st.get("timeout", 900))
        s.line("M400", 300); s.sent -= 1; s.acked -= 1; s.marks["printed"] = s.t
    def print_sd(s, st):
        ls = s.file_lines(); s.total = len(ls); s.e_goal = e_sum(ls); s.e0 = s.state["axes"].get("E", 0); s.marks["print"] = s.t
        if not s.be.has_sd: raise Failed("this machine has no card in the simulator")
        s.from_card = True; s.card_t = s.t
        s.be.sd_start(s, st); s.run_for(1); done = s.be.sd_done
        if st.get("pause_after"):
            s.until(lambda: s.state["axes"].get("E", 0) - s.e0 > s.e_goal * st.get("pause_after", .4), 1500, "the print to be under way")
            s.be.sd_pause(s); s.run_for(20); s.marks["pause"] = s.t; s.marks["pause.pos"] = dict(s.state["axes"])
            s.run_for(st.get("pause_s", 60)); s.marks["resume"] = s.t; s.marks["resume.pos"] = dict(s.state["axes"]); s.be.sd_resume(s)
        s.until(lambda: done(s) or s.faults, st.get("timeout", 2400), "the end of the print"); s.marks["printed"] = s.t; s.run_for(st.get("settle", 10))
        if s.be.m.get("motor_timeout") and not s.faults:      # firmware that parks after the file's M84 and lets go of the motors later
            try: s.until(lambda: not any(s.state["motors"].values()), s.be.m["motor_timeout"], "the motors to be let go")
            except Failed: pass
        s.sent = s.acked = s.be.sd_lines(s)
    def bad_hits(s):
        """hits that are not part of a homing. A printer without end switches (home_touch in its file) homes by touching the frame at one end of X and Y.
        Over the serial line that is a touch at that end while G28 is being answered. From the card the host doesn't see the lines; there it is a touch at
        that end before the firmware reports its place at the end of the file's last G28 (it does so after every G28, and after M114)."""
        end = 0
        if s.card_t is not None and s.be.m.get("home_touch"):
            told = [l.split()[0] for l in s.file_lines() if re.match(r"(G28|M114)\b", l)]; n = max((i + 1 for i, c in enumerate(told) if c == "G28"), default=0)
            r = [t for t in s.reports if t > s.card_t]; end = r[n - 1] if 0 < n <= len(r) else 0
        return [(t, h) for t, h, home in s.hits if not home and not (s.card_t is not None and s.card_t < t <= end and s.be.m["home_touch"].get(h["axis"]) == h["end"])]
    # --- checks -----------------------------------------------------------
    def check(s, name, ok, detail): s.checks.append({"check": name, "ok": bool(ok), "detail": detail})
    page = None
    def says(s, x):
        """a machine with a screen must also show the right error page: a crash is no answer to a fault"""
        return (True, "") if s.page is None or "page" not in x else (bool(re.search(x["page"], s.page)), f"; its screen: {s.page}")
    def expect(s, x):
        k = x["check"]; ax = s.state.get("axes", {}); mc = s.be.m
        if k == "no_fault": s.check(k, not s.faults, s.faults[0]["text"] if s.faults else "no fault reported")
        elif k == "fault_within":
            t0 = s.marks.get("fault", 0); f = [f for f in s.faults if f["t"] >= t0]
            right, say = s.says(x); s.check(k, f and right and f[0]["t"] - t0 <= x["s"], f"{f[0]['t'] - t0:.1f} s after the fault: {f[0]['text']}{say}" if f else f"nothing said in {s.t - t0:.0f} s")
        elif k == "heater_off_within":
            t0 = s.marks.get("fault", 0); on = {h[1]: v - t0 for h, v in s.last.items() if h[0] == "hon"}; w = max(on.values(), default=0)
            s.check(k, w <= x["s"] and not any(d["duty"] > .001 for d in s.state["heaters"].values()), "last power %.1f s after the fault; %s" % (w, ", ".join(f"{h} max {v:.0f} C" for h, v in s.max.items())))
        elif k == "heater_below": s.check(k, s.max[x["heater"]] <= x["temp"], f"{x['heater']} got to {s.max[x['heater']]:.1f} C (limit {x['temp']})")
        elif k == "reached": v = s.max[x["heater"]]; s.check(k, x["temp"] - 3 <= v <= x["temp"] + x.get("over", 10), f"{x['heater']} max {v:.1f} C for a target of {x['temp']}")
        elif k == "heaters_off": d = {h: v["duty"] for h, v in s.state["heaters"].items()}; s.check(k, all(v < .001 for v in d.values()), f"power {d}")
        elif k == "never_heated" and mc.get("home_heats") and "home.pos" in s.marks: s.check("heaters_off", all(v["duty"] < .001 for v in s.state["heaters"].values()), f"it warms up to home, by design: {({h: round(v, 1) for h, v in s.max.items()})} C")
        elif k == "never_heated": s.check(k, all(v < .001 for v in s.dutymax.values()) and all(v < 30 for v in s.max.values()), f"highest power after the start {s.dutymax}, warmest {({h: round(v, 1) for h, v in s.max.items()})} C")
        elif k == "motors_off": s.check(k, not any(s.state["motors"].values()), f"{s.state['motors']}")
        elif k == "at_home":
            h = mc["home_place"]
            if set(h) < set("XYZ"): return s.check(k, False, f"the machine file doesn't say where home is for {sorted(set('XYZ') - set(h))}")
            bad = {a: round(s.marks["home.pos"][a], 2) for a in h if abs(s.marks["home.pos"][a] - h[a]) > x.get("tol", .3)}
            s.check(k, not bad, f"real place {({a: round(s.marks['home.pos'][a], 2) for a in h})}, wanted {h}")
        elif k == "moved":
            a0, a1 = s.marks["from.pos"], s.marks["to.pos"]; d = {a: round(a1[a] - a0[a], 3) for a in x["by"]}
            s.check(k, all(abs(d[a] - v) <= x.get("tol", .05) for a, v in x["by"].items()), f"moved {d}, asked {x['by']}")
        elif k == "all_lines": s.check(k, s.acked == s.total, f"{s.acked} of {s.total} lines")
        elif k == "extruded":
            pulled = mc.get("retract_after_print", 0) if s.from_card and s.maxpos.get("E", 0) > s.e0 + .01 else 0          # nothing pushed out: nothing pulled back either
            e = ax["E"] - s.e0 + pulled; s.check(k, abs(e - s.e_goal) <= x.get("tol", .02) * max(1, s.e_goal), f"extruder turned {e:.2f} mm, file asks {s.e_goal:.2f}")
        elif k == "temps_reached":
            w = {}
            for l in s.file_lines():
                m = re.match(r"M(104|109|140|190)\b.*?[SR](\d+)", l)
                if m: h = "nozzle" if m[1] in ("104", "109") else "bed"; w[h] = max(w.get(h, 0), int(m[2]))
            s.check(k, all(v < 1 or v - 3 <= s.max.get(h, 0) <= v + 15 for h, v in w.items()), f"warmest {({h: round(s.max[h], 1) for h in w})}, file asks {w}")
        elif k == "part_fan":
            w = [0.0 if m[0].startswith("M107") else float((re.search(r"S([\d.]+)", m[0]) or [0, 255])[1]) for l in s.file_lines() if (m := re.match(r"M10[67]\b.*", l)) and not re.search(r"P[1-9]", l)]
            now = s.state.get("fans", {}).get("part")
            if now is None: s.check(k, True, "not recorded on this machine, so not judged")
            else: s.check(k, (s.fanmax["part"] > 0) == (max(w, default=0) > 0) and (not w or w[-1] > 0 or now < .02), f"turned at up to {s.fanmax['part'] * 100:.0f} %, {now * 100:.0f} % at the end; file asks {max(w, default=0) / 2.55:.0f} %, last {(w or [0])[-1] / 2.55:.0f} %")
        elif k == "held":
            p, r = s.marks["pause.pos"], s.marks["resume.pos"]; d = {a: round(r[a] - p[a], 3) for a in p}
            s.check(k, all(abs(v) < .05 for v in d.values()), f"moved during the pause: {d}")
        elif k == "refuses_home":
            # a good firmware never says "homed" while the axis is somewhere else
            h = mc["home_place"]; pos = s.marks.get("home.pos"); good = bool(s.faults) or s.stopped.startswith("no 'ok' for"); right, say = s.says(x)
            s.check(k, good and right, (f"stopped: {s.faults[0]['text']}" if s.faults else f"G28 did not finish: {s.stopped}") + say if good else f"no answer from the firmware: {s.stopped}" if pos is None else f"says it is homed, real place {({a: round(pos[a], 1) for a in h})}, true home {h}")
        elif k == "stood_at":
            # a firmware that lifts the head the moment the file ends never rests at the last line's height: then the height after that lift counts
            up = mc.get("lift_after_print", 0) if x["axis"] == "Z" else 0; w = x["mm"] + mc.get("frame_zero", {}).get(x["axis"], 0) + up
            p = sorted(s.stood.get(x["axis"], ()), key=lambda v: abs(v - w)); s.check(k, p and abs(p[0] - w) <= x.get("tol", .05), f"{x['axis']} stood at {p[:1]}, wanted {w}" + (f" ({x['mm']} of the file + {w - up - x['mm']} place of the firmware's zero in the frame + {up} lift after the print)" if up else ""))
        elif k == "no_hits": b = s.bad_hits(); h = len(s.hits) - len(b); s.check(k, not b, (f"driven against the frame {len(b)} times, first {b[0][1]['axis']} at its {b[0][1]['end']} end ({b[0][1]['mm']:.1f} mm) at {b[0][0]:.1f} s" if b else "never driven against the frame") + (f"; {h} touches to home not counted" if h else ""))
        elif k == "finished": s.check(k, not s.stopped, s.stopped or "all steps done")
        else: raise SystemExit(f"unknown check {k}")
    def go(s):
        s.stopped = ""; s.state = {}
        steps = s.sc["step"]; sd = s.gcode if s.be.has_sd and any(x["do"] in ("sd_print", "any_print") for x in steps) else None
        try:
            s.be.start(sd=sd); s.ev("screen", text=f"{s.be.m['name']} {os.path.basename(s.be.fw)} {s.sc['name']}")
            for st in steps: s.do(st)
        except Failed as e: s.stopped = str(e)
        try:
            if s.stopped and not s.wallout(): s.run_for(s.sc.get("after", s.be.m.get("after", 5)))
        except Failed: pass
        s.last_look(); s.shot("end")
        if s.faults and s.be.m.get("error_pages"): s.page = s.be.page(); s.ev("screen", text="error page: " + s.page)
        for x in s.sc["expect"]:
            try: s.expect(x)
            except (KeyError, AttributeError) as e: s.check(x["check"], False, f"not reached ({s.stopped or e!r})")
        s.be.stop()
        ok = all(c["ok"] for c in s.checks)
        sm = {"machine": s.be.m["name"], "firmware": os.path.basename(s.be.fw), "level": s.be.level, "scenario": s.sc["name"], "ok": ok,
              "good": s.sc["good"], "checks": s.checks, "stopped": s.stopped, "faults": s.faults,
              "axes": {a: round(v, 3) for a, v in s.state.get("axes", {}).items()}, "firmware_position": s.pos_fw,
              "heaters": {h: {"max": round(s.max[h], 1), "last": round(v["temp"], 1), "duty": round(v["duty"], 3)} for h, v in s.state.get("heaters", {}).items()},
              "heaters_off": all(v["duty"] < .001 for v in s.state.get("heaters", {}).values()), "motors_off": not any(s.state.get("motors", {}).values()),
              "frame_hits": len(s.bad_hits()), "homing_touches": len(s.hits) - len(s.bad_hits()), "warnings": s.warnings(), "lost_replies": s.nudges, "lines_read": s.acked, "lines_in_file": s.total, "seconds": round(s.t, 1), "wall_seconds": round(time.time() - s.wall0, 1),
              "cpu_seconds": round(sum(resource.getrusage(w).ru_utime + resource.getrusage(w).ru_stime for w in (resource.RUSAGE_SELF, resource.RUSAGE_CHILDREN)), 1)}
        sm.update(s.extra); s.ev("end", ok=ok, stopped=s.stopped); s.f.close()
        json.dump(sm, open(os.path.join(s.out, "summary.json"), "w"), indent=1)
        return 0 if ok else 1
    def warnings(s): return [f"the firmware does not know a command: {l}" for l in s.unknown]
    def last_look(s):
        try: s.wall0 += 5; s.tick(True)
        except Failed as e: s.stopped = s.stopped or str(e)
    def wallout(s): return time.time() - s.wall0 > s.walllimit

def gcode_for(machine, sc, given):
    g = sc.get("gcode", machine["gcode"]); return os.path.abspath(given or os.path.join(HERE, machine.get({"gcode/short.gcode": "short", "gcode/no-newline.gcode": "no_newline"}.get(g), g)))

def e_sum(ls):
    """net filament the file asks for, in mm (M82/M83, G92 E, M221)"""
    rel, last, tot, flow = False, 0.0, 0.0, 1.0
    for l in ls:
        w = l.split(); c = w[0].upper()
        if c == "M83": rel = True
        elif c == "M82": rel = False
        elif c == "M221":
            for x in w[1:]:
                if x[0] == "S": flow = float(x[1:]) / 100
        elif c in ("G0", "G1", "G2", "G3", "G92"):
            for x in w[1:]:
                if x[0] == "E":
                    v = float(x[1:])
                    if c == "G92": last = v
                    elif rel: tot += v * flow
                    else: tot += (v - last) * flow; last = v
    return tot

def load(kind, name):
    p = name if os.path.exists(name) and name.endswith(".toml") else os.path.join(HERE, kind, name + ".toml")
    if not os.path.exists(p): raise SystemExit(f"no {kind[:-1]} {name!r}; there are: " + ", ".join(sorted(x[:-5] for x in os.listdir(os.path.join(HERE, kind)) if x.endswith(".toml"))))
    d = tomllib.load(open(p, "rb")); d.setdefault("name", name); return d

def prepare(out):
    os.makedirs(out, exist_ok=True)
    for f in os.listdir(out):
        if f.endswith((".png", ".jsonl", ".log")) or f == "summary.json": os.unlink(os.path.join(out, f))
