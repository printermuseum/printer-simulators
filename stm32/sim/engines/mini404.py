"""Prusa Buddy board (STM32F407) in vintagepc's MINI404, a QEMU 11 fork. Level A: Prusa's own signed .bbf file, unchanged,
started by Prusa's own bootloader, on an emulated processor. G-code goes in through the printer's own USB serial port.
What is judged comes from the emulated parts: motor driver steps, block temperature, heater power, probe state.
Emulated time is counted by instructions (-icount), so a slow computer changes how long a run takes, not its result."""
import hashlib, json, os, re, select, shutil, socket, struct, subprocess, sys, tempfile, threading, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import core, util
V = os.path.join(core.HERE, "vendor")
# The probe model of the emulator: pinda_update() ends in 'setbe %bpl' (closed when Z <= bed). Changed in a COPY of the emulator
# for two scenarios. The bytes around it must match, otherwise the run stops.
PROBE = bytes.fromhex("3987b0030000" "400f96c5" "4038afb4030000")
PROBE_FAULT = {"inverted": bytes.fromhex("3987b0030000" "400f97c5" "4038afb4030000"),   # seta: open near the bed, closed away from it
               "dead": bytes.fromhex("3987b0030000" "31ed6690" "4038afb4030000")}        # xor ebp,ebp: never closes

class Mini(core.Backend):
    level, has_sd = "A", True
    ready = r"action:prompt_end"; ack_re = None
    fault_re = r"^Error:|Printer halted|kill\(\)|MINTEMP|MAXTEMP|Thermal Runaway|Heating Failed|Homing Failed|homing failed"
    every = 0.1; nudge = 10; p = None; tickaddr = None
    def __init__(s, *a):
        super().__init__(*a); s.tmp = tempfile.mkdtemp(prefix="mini404-", dir=s.out); s.off = 0; s.lt = 0; s.notes = []; s.probe = None; s.stuck = {}
        s.sha = hashlib.sha256(open(s.fw, "rb").read()).hexdigest()[:16]; s.scr_buf = b""; s.buf = b""; s.sdname = None
    # --- emulator process
    def launch(s, usb, icount=True):
        d = s.tmp; exe = os.path.join(V, "mini404", "qemu-system-buddy")
        if s.probe:
            b = open(exe, "rb").read()
            if b.count(PROBE) != 1: raise SystemExit("this emulator is not the one the probe faults were made for")
            exe = os.path.join(d, "qemu-probe-" + s.probe); open(exe, "wb").write(b.replace(PROBE, PROBE_FAULT[s.probe])); os.chmod(exe, 0o755)
        bbf = open(s.fw, "rb").read(); n = struct.unpack_from("<I", bbf, 96)[0]
        if hashlib.sha256(bbf[96:576 + n]).digest() != bbf[64:96]: raise SystemExit("firmware file is damaged (its own checksum does not match)")
        # the real flash: bootloader at 0x08000000, the file without its 64-byte signature at 0x08020000
        open(d + "/flash.bin", "wb").write(open(s.boot, "rb").read().ljust(0x20000, b"\xff") + bbf[64:576 + n])
        a = [exe, "-L", V + "/mini404/pc-bios", "-machine", "prusa-mini", "-kernel", "flash.bin", "-display", "none", "-icount", "shift=3,sleep=off",
             "-global", "STM32F4xx-usb.cdc_baud=115200", "-global", "p404-scriptcon.no_echo=true"]
        for i, f in (("stm32usbfscdc", "cdc"), ("p404-scriptcon", "scr")): a += ["-chardev", f"socket,id={i},path={f},server=on,wait=on"]
        a += ["-qmp", "unix:qmp,server=on,wait=on"]
        # network: none; for "sim serve" a closed one: restrict=on lets nothing out, and its web page is reachable from this computer only
        a += ["-netdev", f"user,id=mini-eth,restrict=on,hostfwd=tcp:127.0.0.1:{s.net}-:80"] if s.net else ["-nic", "none"]
        a += os.environ.get("SIM_QEMU_ARGS", "").split()
        # cache=unsafe: no waiting for this computer's disk. The emulated clock runs on during such a wait, and on a busy computer the firmware then gave the stick up
        if usb: a += ["-drive", "id=stick,format=raw,file=usb.img,cache=unsafe", "-device", "usb-storage,drive=stick"]
        s.log = open(d + "/emulator.log", "w")
        s.p = subprocess.Popen(a, cwd=d, env={"LD_LIBRARY_PATH": V + "/mini404/lib", "HOME": d, "PATH": "/usr/bin"}, stdin=subprocess.DEVNULL, stdout=s.log, stderr=subprocess.STDOUT, preexec_fn=util.die_with_us)
        s.cdc, s.scr, q = s.conn("cdc"), s.conn("scr"), s.conn("qmp"); s.q = q.makefile("rw")
        if not s.q.readline(): raise SystemExit("emulator did not start:\n" + open(d + "/emulator.log").read()[-1500:])
        s.qmp("qmp_capabilities"); s.cdc.setblocking(False)
        s.scr.settimeout(20); s.prev_tick = 0
    def conn(s, n):
        cwd = os.getcwd()
        for _ in range(400):
            if s.p.poll() is not None: raise SystemExit("emulator did not start:\n" + open(s.tmp + "/emulator.log").read()[-1500:])
            c = socket.socket(socket.AF_UNIX)
            try: os.chdir(s.tmp); c.connect(n); return c        # relative: a socket path may only be 107 characters
            except OSError: c.close(); time.sleep(.05)
            finally: os.chdir(cwd)
        raise SystemExit("emulator does not answer")
    def qmp(s, e, **a):
        s.q.write(json.dumps({"execute": e, "arguments": a}) + "\n"); s.q.flush()
        while True:
            l = s.q.readline()
            if not l: raise core.Failed("emulator ended by itself: " + open(s.tmp + "/emulator.log").read()[-300:])
            r = json.loads(l)
            if "return" in r: return r["return"]
            if "error" in r: raise SystemExit(f"emulator: {r['error']}")
    # --- looking at the emulated parts without touching them: read the records of the parts in the emulator's own memory.
    # (Its console and monitor can tell the same, but every question there disturbs the USB traffic and costs time.)
    # Layouts: MINI404 parts/tmc2209.c, heater.c, pinda.c. Each record is found by its fixed values and must be there exactly once.
    def areas(s):
        areas = []
        for l in open(f"/proc/{s.p.pid}/maps"):
            f = l.split(); lo, hi = (int(x, 16) for x in f[0].split("-"))
            if f[1].startswith("rw") and (len(f) < 6 or f[5] == "[heap]") and hi - lo < 64 << 20:
                try: areas.append((lo, os.pread(s.mem, hi - lo, lo)))
                except OSError: pass
        return areas
    @staticmethod
    def one(areas, sig, what):
        def hits(b):
            i = b.find(sig)
            while i >= 0: yield i; i = b.find(sig, i + 1)
        r = [lo + i for lo, b in areas for i in hits(b)]
        if len(r) != 1: raise SystemExit(f"{len(r)} records for {what} in this emulator, wanted 1")
        return r[0]
    def find(s):
        s.mem = os.open(f"/proc/{s.p.pid}/mem", os.O_RDWR); s.tim = None; s.hwpwm = False; areas = s.areas(); one = lambda sig, what: s.one(areas, sig, what)
        f = s.m["frame"]; st = lambda n, per: struct.pack("<QHxxI", n, 16, per)
        s.rec = {"X": one(st(f["X"] * 1600, 1600), "motor X"), "Y": one(st(f["Y"] * 1600, 1600), "motor Y"), "Z": one(st(f["Z"] * 6400, 6400), "motor Z"), "E": one(st(0, 5120), "motor E"),
                 "nozzle": one(struct.pack("<ff", 3.0, 25.0), "nozzle heater"), "bed": one(struct.pack("<ff", 0.3, 25.0), "bed heater"),
                 "probe": one(struct.pack("<16f16I", *[1.0] * 16, *[6400] * 16), "probe")}
        s.ram = next(int(re.findall(r"0x[0-9a-f]+", l)[-1], 16) for l in s.qmp("human-monitor-command", **{"command-line": "info ramblock"}).splitlines() if ".sram " in l)
    # Heater power. Firmware 6.4.2 switches the two channels of timer 3 on and off itself, and the emulator's heater measures those pulses in ms. Firmware 9.2.0
    # lets the timer make the pulses (compare value of 255, 20 Hz); the emulator's heater takes every such value as "on", or as 0, so a good firmware
    # saw a heater that did not heat. For such a firmware the power is taken from the timer's own registers and given to the heater.
    def heater_power(s):
        if not s.tim: return
        ccer, arr, c3, c4 = s.peek(s.tim - 8, "<I")[0], *s.peek(s.tim + 4, "<I"), *s.peek(s.tim + 20, "<II")
        on = {"nozzle": bool(ccer & 0x1000) * c4, "bed": bool(ccer & 0x100) * c3}
        if any(0 < v < arr for v in on.values()): s.hwpwm = True
        if s.hwpwm:
            for h, v in on.items(): os.pwrite(s.mem, struct.pack("<H", min(255, v * 255 // max(1, arr))), s.rec[h] + 118); os.pwrite(s.mem, b"\1", s.rec[h] + 161)      # heater.c: custom_pwm, use_custom_pwm
    def find_timer(s): s.tim = s.one(s.areas(), struct.pack("<7I", 16383, 255, 0, 0, 0, 21000, 21000), "timer 3")      # PSC, ARR, RCR, CCR1-4 as every firmware here leaves them at the start
    def peek(s, addr, fmt):
        try: return struct.unpack(fmt, os.pread(s.mem, struct.calcsize(fmt), addr))
        except (OSError, struct.error): raise core.Failed("the emulator ended by itself: " + open(s.tmp + "/emulator.log").read()[-300:]) from None
    def script(s, *cmds):
        """emulator's own console: one number back per question"""
        out = []
        for c in cmds:
            s.scr.sendall(c.encode() + b"\r")
            if "Get" not in c: time.sleep(.01); continue
            while True:
                m = re.search(rb"(-?\d+(?:\.\d+)?)\r?\n", s.scr_buf)
                if m: s.scr_buf = s.scr_buf[m.end():]; out.append(float(m[1])); break
                s.scr_buf += s.scr.recv(4096)
        return out
    def stick(s, files): util.fat_card(s.tmp + "/usb.img", files)
    # --- first start: the firmware copies its pictures from the .bbf on the USB stick to its flash, as a new printer does
    def install(s):
        st = os.path.join(V, "state"); os.makedirs(st, exist_ok=True); x, j, bl = (f"{st}/{s.sha}.{e}" for e in ("xflash", "json", "boot"))
        s.boot = V + "/fw/mini-bootloader-2.5.0.bin"
        if not all(map(os.path.exists, (x, j, bl))):
            print("first start of this firmware: installing its resources, about a minute", file=sys.stderr)
            p, s.probe = s.probe, None; s.stick([(s.fw, "fw.bbf")]); s.launch(True); t = time.time(); b = b""
            asked = 60
            while b"prompt_end" not in b and b"\nok" not in b:
                if time.time() - t > 900: raise SystemExit("firmware never finished its installation, see " + s.tmp)
                if b and time.time() - t > asked: asked += 60; s.cdc.sendall(b"M105\n")      # its last lines can get lost on the way: ask
                time.sleep(.2)
                try: b += s.cdc.recv(65536)
                except BlockingIOError: pass
            time.sleep(8); a = s.find_tick()
            # a newer firmware also brings its bootloader up to date (9.2.0: 2.5.0 -> 2.6.0) and does it again when that is lost: keep what it left
            s.qmp("pmemsave", val=0x08000000, size=0x20000, filename="boot"); shutil.copy(s.tmp + "/boot", bl + f".{os.getpid()}"); os.replace(bl + f".{os.getpid()}", bl)
            s.kill(); shutil.copy(s.tmp + "/Prusa_Mini_xflash.bin", x + f".{os.getpid()}"); os.replace(x + f".{os.getpid()}", x)
            f = j + f".{os.getpid()}"
            with open(f, "w") as w: json.dump({"firmware": os.path.basename(s.fw), "ticks": a}, w)
            os.replace(f, j); s.probe = p
            for f in ("Prusa_Mini_xflash.bin", "Prusa_Mini_eeprom.bin", "usb.img", "cdc", "scr", "qmp"): os.path.exists(s.tmp + "/" + f) and os.unlink(s.tmp + "/" + f)
        s.boot = bl; shutil.copy(x, s.tmp + "/Prusa_Mini_xflash.bin"); s.ticks = json.load(open(j))["ticks"]; s.tickaddr = s.ticks[0]
    def find_tick(s):
        """the firmware's own 1 kHz counters: words in RAM that only count up, all by about the same"""
        d = []
        for i in range(5):
            s.qmp("stop"); s.qmp("pmemsave", val=0x20000000, size=0x20000, filename="ram"); s.qmp("cont")
            b = open(s.tmp + "/ram", "rb").read(); d.append(struct.unpack("<%dI" % (len(b) // 4), b)); time.sleep(.3 + .2 * i)
        c = [0x20000000 + 4*k for k in range(len(d[0])) if 3000 < d[0][k] < 3e6 and all(20 < d[i+1][k] - d[i][k] < 60000 for i in range(4))]
        c = [a for a in c if all(abs(d[i][(a - 0x20000000) // 4] - d[i][(c[0] - 0x20000000) // 4]) < 3000 for i in range(5))]
        if not c: raise SystemExit("no millisecond counter found in this firmware")
        return c
    # --- Backend
    def start(s, sd=None):
        s.install()
        if sd: s.stick([(sd, "PRINT.GCO")])
        s.launch(bool(sd)); s.find()
    def kill(s):
        if s.p and s.p.poll() is None:
            try: s.qmp("quit")
            except Exception: pass
            try: s.p.wait(5)
            except subprocess.TimeoutExpired: s.p.kill(); s.p.wait()
        for c in (s.cdc, s.scr): c.close()
    def stop(s):
        if s.p: s.kill(); shutil.copy(s.tmp + "/emulator.log", s.out + "/emulator.log")
        shutil.rmtree(s.tmp, ignore_errors=True)
    def step(s):
        if select.select([s.cdc], [], [], .02 if s.quiet else .004)[0]: s.buf += s.cdc.recv(65536)
        w = s.peek(s.ram + s.tickaddr - 0x20000000, "<I")[0]
        if w != s.stood[0]: s.stood = (w, s.used())
        elif (w or s.restarts) and s.used() - s.stood[1] > 1: s.other_clock(w); w = s.peek(s.ram + s.tickaddr - 0x20000000, "<I")[0]
        if w + 500 < s.prev_tick and w < 60000:
            s.off += s.prev_tick; s.prev_tick = 0; s.restarts += 1; s.notes.append({"kind": "fault", "text": "the firmware restarted itself (its clock began again at 0)"}); s.look_at = s.off / 1000 + 4
        if s.prev_tick <= w < s.prev_tick + 600000: s.prev_tick = w
        if s.look_at and s.now() > s.look_at: s.look_at = None; s.why()
        if s.p.poll() is not None: raise core.Failed("the emulator ended by itself: " + open(s.tmp + "/emulator.log").read()[-300:])
        if s.rec and not s.tim and not s.restarts and s.prev_tick > 3500: s.find_timer()
        s.heater_power(); s.touches()
        *l, s.buf = s.buf.split(b"\n"); s.lines += [x.decode(errors="replace").strip() for x in l if x.strip()]
    quiet = True; look_at = None; net = None; rec = None; tim = None; hwpwm = False; stood = (-1, 0); ticks = (); restarts = 0
    def used(s):
        """seconds the emulator has worked: on a busy computer it can get nothing for a minute, and that is no fault of the firmware"""
        f = open(f"/proc/{s.p.pid}/stat").read().rsplit(")", 1)[1].split(); return (int(f[11]) + int(f[12])) / os.sysconf("SC_CLK_TCK")
    def other_clock(s, w):
        """some of its counters stop on its crash page: go on with one that still runs, without a jump in time"""
        rd = lambda: [s.peek(s.ram + a - 0x20000000, "<I")[0] for a in s.ticks]
        a = rd(); time.sleep(.3); b = rd(); run = [i for i in range(len(a)) if 0 < b[i] - a[i] < 60000]
        if run: s.tickaddr = s.ticks[run[0]]; s.off += s.prev_tick - b[run[0]]; s.prev_tick = b[run[0]]; s.stood = (-1, s.used())
        elif s.used() - s.stood[1] > 30: raise core.Failed("the firmware's clock stood still while the emulator worked for 30 s: it hangs")
    def why(s):
        """after a restart: the sentence of its crash page, if it still stands in the chip's memory"""
        for i, (a, n) in enumerate(((0x10000000, 0x10000), (0x20000000, 0x20000))):
            s.qmp("pmemsave", val=a, size=n, filename="ram"); m = re.search(rb"motor driver communication\s+error", open(s.tmp + "/ram", "rb").read())
            if m: raise core.Failed("its crash page says: motor driver communication error (FINDINGS.md: G28 with no wait before it from the stick; the emulator loses the driver's answer)")
    def now(s): return (s.off + s.prev_tick) / 1000
    def note(s): n, s.notes = s.notes, []; return n
    def send(s, b): s.quiet = False; s.cdc.setblocking(True); s.cdc.sendall(b); s.cdc.setblocking(False)
    touched = ()
    def touches(s):
        """looked at in every step (a few thousandths of a second), so that a short touch isn't missed"""
        if not s.rec: return
        for a in "XYZ":
            step, mx = s.peek(s.rec[a] - 8, "<qQ"); h = "min" if step <= 0 else "max" if step >= mx else None
            if h and s.stuck.get(a) != h: s.touched = [*s.touched, {"axis": a, "end": h, "mm": step / 16 / s.m["steps_per_mm"][a]}]
            s.stuck[a] = h
    def sample(s):
        ax, mot = {}, {}; s.touches(); hits, s.touched = s.touched, []
        for a in "XYZE":
            en, _, _, _, step, mx = s.peek(s.rec[a] - 12, "<BBBBqQ")
            mm = step / 16 / s.m["steps_per_mm"][a]; ax[a] = mm; mot[a] = bool(en)
        he = {h: {"temp": s.peek(s.rec[h] + 8, "<f")[0], "duty": s.peek(s.rec[h] + (118 if s.hwpwm else 112), "<H")[0] / 255} for h in ("nozzle", "bed")}
        return {"axes": ax, "heaters": he, "motors": mot, "endstops": {"Z probe": bool(s.peek(s.rec["probe"] + 140, "B")[0])}, "hits": hits}
    def fault(s, target, type, **k):
        n = {"nozzle": "", "bed": "1"}.get(target)
        if target == "switch": raise SystemExit("a switch fault must be given before the start (scenario: before_start)")
        if type == "stuck": t = s.script(f"thermistor{n}::GetTemp()")[0]; s.script(f"thermistor{n}::Set({k.get('at', t):.1f})")
        else: s.script(f"thermistor{n}::" + {"open": "Disconnect()", "short": "Short()", "ok": "Restore()"}[type])
    def screenshot(s, png):
        if not s.p or s.p.poll() is not None: return None
        s.qmp("screendump", filename="s.ppm"); return util.ppm_to_png(s.tmp + "/s.ppm", png)
    def page(s):
        """the title on its red error page, known by its picture (machine file, error_pages)"""
        s.qmp("screendump", filename="s.ppm"); d = open(s.tmp + "/s.ppm", "rb").read(); w = int(d.split(None, 4)[1]); px = d[-w*340*3:] if len(d) > w*340*3 else d[-w*320*3:]
        h = hashlib.sha1(bytes(min(px[i:i+3]) > 180 for i in range(26*w*3, 44*w*3, 3))).hexdigest()[:10]; return s.m["error_pages"].get(h, f"unknown page {h}")
    def click(s, r, turns=0):
        for _ in range(abs(turns)): s.script(f"encoder-input::Twist({1 if turns > 0 else -1})"); r.run_for(.3)
        s.script("encoder-input::Push()"); r.run_for(1)

    # A factory-new printer first wants its language and set-up pages answered; M23/M24 say "ok" before that and do nothing. So: the knob, as a person would.
    # each number = that many clicks of the knob (down is negative), then a press: English, OK, Done, no network OK, no self-test, Continue, Continue,
    # Print, the file, PRINT, "calibration not done" IGNORE; then, if the file is not from PrusaSlicer for this printer, "not fully compatible" PRINT
    def first_start(s, r):
        # with a network cable: English, OK, Done, "connected" OK, Prusa Connect NO, self-test NO, Continue, Continue. Without: see above
        pages = (-1, 0, -2, 0, -1, -1, 0, 0) if s.net else (-1, 0, -2, 0, -1, 0, 0)
        for n in pages[:len(pages) - s.m.get("fewer_pages", 0)]: s.click(r, n); r.run_for(2)
    def sd_start(s, r, st):
        s.first_start(r)
        for n in (0, 0, 0, 0): s.click(r, n); r.run_for(2)
        r.shot("start"); r.run_for(1)
        if "M862" not in open(r.gcode).read(): s.click(r, -1)

def run(machine, firmware, config, gcode, scenario, out):
    if config: raise SystemExit("Prusa MINI: the configuration is inside the firmware file, --config has no meaning")
    out = os.path.abspath(out); core.prepare(out); sc = core.load("scenarios", scenario)
    fw = firmware or os.path.join(core.HERE, machine["firmware"])
    if not os.path.exists(fw): raise SystemExit(f"{fw} is missing: run fetch.sh mini")
    b = Mini(machine, os.path.abspath(fw), config, out); b.probe = sc.get("switch")
    try: return core.Runner(b, sc, core.gcode_for(machine, sc, gcode), out).go()
    finally: b.stop() if os.path.exists(b.tmp) else None
