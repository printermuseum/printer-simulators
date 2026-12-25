"""STM32F103 printer boards (Creality 4.2.2 / 4.2.7 / 4.5.2, BTT SKR Mini E3) in Antmicro's Renode. Level A: the firmware.bin as it
goes on the SD card, unchanged, at the address the board's bootloader puts it, on an emulated Cortex-M3.
Renode and this program take turns (run a few ms, look, answer), so a run gives the same result on a slow computer.
Around the chip: sim/renode/Plant.cs (motors, switches, heater pins, ADC, clock, flash) and sim/physics.py (heat)."""
import hashlib, json, os, re, shutil, subprocess, sys, tempfile, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import core, physics, util
V = os.path.join(core.HERE, "vendor", "renode"); CS = os.path.join(core.HERE, "sim", "renode", "Plant.cs")

CHIP = """
rcc: Miscellaneous.SimF1Rcc @ sysbus 0x40021000
flashctl: Miscellaneous.SimF1Flash @ sysbus 0x40022000
dwt: Miscellaneous.DWT @ sysbus 0xE0001000
    frequency: 72000000

bitPeripherals: Miscellaneous.BitBanding @ sysbus <0x42000000, +0x2000000>
    peripheralBase: 0x40000000

bitRam: Miscellaneous.BitBanding @ sysbus <0x22000000, +0x200000>
    peripheralBase: 0x20000000

sdio: Miscellaneous.SimF1Sdio @ sysbus 0x40018000
    IRQ -> nvic@49
    DMARequest -> dma2@4

adc1: Miscellaneous.SimF1Adc @ sysbus 0x40012400
    IRQ -> nvic@18
    DMARequest -> dma1@1
iwdg: Timers.STM32_IndependentWatchdog @ sysbus 0x40003000
    frequency: 40000
    windowOption: false
    defaultPrescaler: 0x4
"""

def own_timer(m):
    """Renode's timer block -> ours, with the same interrupt lines (timer 1 and 8 have four: update, compare; the rest are not used by Marlin)"""
    irq = sorted({(n, k) for l in m[3].splitlines() for n, k in re.findall(r"^    (\w+) -> .*?nvic@(\d+)", l)})
    use = [k for n, k in irq if n in ("IRQ", "CaptureCompareInterrupt")]
    return f"{m[1]}: Miscellaneous.SimF1Timer @ sysbus {m[2]}\n" + "".join(f"    IRQ -> nvic@{k}\n" for k in use) + "    frequency: 72000000\n"

class Board(core.Backend):
    level = "A"; ready = r"Free Memory"
    ack_re = None; every = 0; nudge = 0
    fault_re = r"^Error:|Printer halted|Homing Failed|Heating Failed|Thermal Runaway|MINTEMP|MAXTEMP|kill\(\)"
    p = None; quiet = True; dt = .05; models = (CS,); adcname = "adc1"
    def __init__(s, *a):
        super().__init__(*a); s.tmp = tempfile.mkdtemp(prefix="renode-", dir=s.out); s.buf = b""; s.t = 0.0; s.st = None; s.switch = s.saved = None; s.blank = False; s.has_sd = "sd" in s.m; s.lcd = b""; s.shown = {}; s.notes = []
        s.heat = {h: physics.Heater(c["rate"], c["tau"], curve=c.get("curve"), inline=c.get("inline", 0)) for h, c in s.m["heaters"].items()}; s.adc = {}; s.texts = []
    def pin(s, p): return f"gpioPort{p[1]}", int(p[2:])
    def chip(s):
        b = open(V + "/platforms/cpus/stm32f103.repl").read()
        b = b[:b.index("\ngpioPortA:\n    0 -> timer2")] + "\n"                       # drops pin-to-timer inputs and the file that Renode would download
        b = re.sub(r"(sram: Memory.MappedMemory @ sysbus 0x20000000\s+size: )\S+", r"\g<1>" + hex(s.m.get("ram", 0x10000)), b)      # the chip's real RAM, not Renode's 256 MB
        b = b.replace("frequency: 10000000", "frequency: 72000000").replace("GPIOPort.STM32F1GPIOPort", "Miscellaneous.SimF1Port")
        b = re.sub(r"\n    invertedAFPins:.*", "", b); b = re.sub(r"afio: \S+", "afio: Miscellaneous.SimF1Afio", b).replace("    gpioPorts: [", "    ports: [")
        b = re.sub(r"(timer\d+): Timers.STM32_Timer @ sysbus (\S+)\n((?:    .*\n)+)", own_timer, b); b = re.sub(r" \| dma\d@\d|(?<=-> )dma\d@\d \| ", "", b)
        b = b[:b.index("dma1: ")] + "dma1: Miscellaneous.SimF1Dma @ sysbus 0x40020000\n    [1-7] -> nvic@[11-17]\n\ndma2: Miscellaneous.SimF1Dma @ sysbus 0x40020400\n    [1-4] -> nvic@[56-59]\n\n" + b[b.index("afio: "):]
        # Renode's file has no pins for timer 8 (RM0008: channels 1-4 = PC6-PC9; the SKR Mini E3 V2.0 drives its part fan with it), and gives
        # those pins to timer 3, which only gets them by a pin remap that none of the firmwares here asks for
        b, n = re.subn(r" \| gpioPortC#0[6-9]@03", "", b); assert n == 4
        b += "\ntimer8:\n" + "".join(f"    {i} -> gpioPortC#0{6+i}@08\n" for i in range(4)) + "\n"
        return b + CHIP
    def platform(s):
        b = s.chip(); pin = s.pin
        w = {}; m = s.m; s.axes = list(m["axes"]); s.heaters = list(m["heaters"]) + list(m.get("fans", {}))
        def wire(p, dst): g, n = pin(p); w.setdefault(g, {}).setdefault(n, []).append(dst)
        for i, a in enumerate(s.axes):
            c = m["axes"][a]
            for k, o in (("step", 0), ("dir", 1), ("enable", 2)): wire(c[k], f"plant@{4*i+o}")
        for i, h in enumerate(s.heaters): wire((m["heaters"].get(h) or m["fans"][h])["pin"], f"plant@{40+i}")
        ee = m.get("eeprom"); spi = m.get("sd", {}).get("select")
        if spi: wire(spi, "spi1@0"); b += "\nspi1: Miscellaneous.SimF1SpiCard @ sysbus 0x40013000\n    dma: dma1\n    IRQ -> nvic@35\n    RxRequest -> dma1@2\n    TxRequest -> dma1@3\n"
        s.cfg = [f"sysbus.{pin(p)[0]} FloatHigh {pin(p)[1]}" for p in {c["enable"] for c in m["axes"].values()} | ({ee["sda"], ee["scl"]} if ee else set())]
        if ee: wire(ee["scl"], "plant@48"); wire(ee["sda"], "plant@49")
        soft = [(i, m["axes"][a]["uart"]) for i, a in enumerate(s.axes) if "uart" in m["axes"][a]]; s.after = [f"sysbus.plant TmcLine {i} {i} {m['board']['uart_baud']}" for i, _ in soft]
        for i, p in soft: wire(p, f"plant@{52+i}"); s.cfg.append(f"sysbus.{pin(p)[0]} FloatHigh {pin(p)[1]}")
        b += "".join(f"\n{g}:\n" + "".join(f"    {n} -> {' | '.join(d)}\n" for n, d in sorted(x.items())) for g, x in w.items())
        out = []
        for i, a in enumerate(s.axes):
            c = m["axes"][a]; n = c["steps"]
            s.cfg.append(f"sysbus.plant Axis {i} {round(c['frame'][0]*n)} {round(c['frame'][1]*n)} {round(c['start']*n)} {str(bool(c['forward'])).lower()} true")
            if "stop" in c:
                g, k = pin(c["stop"]); out.append(f"    {i} -> {g}@{k}")
                f = s.switch if s.switch and a == "Z" else "none"
                s.cfg.append(f"sysbus.plant Stop {i} {i} {round(c['stop_at']*n)} {str(c.get('stop_end') == 'max').lower()} {str(c.get('stop_high', True)).lower()} \"{f}\"")
        for i, p in enumerate(m["board"].get("idle_high", [])): g, k = pin(p); out.append(f"    {20+i} -> {g}@{k}"); s.cfg.append(f"sysbus.plant Level {20+i} {str(not (s.card and p == m['sd']['detect'])).lower()}")
        for i, p in enumerate(m["board"].get("idle_low", [])): g, k = pin(p); out.append(f"    {30+i} -> {g}@{k}"); s.cfg.append(f"sysbus.plant Level {30+i} false")
        if ee: g, k = pin(ee["sda"]); out.append(f"    40 -> {g}@{k}"); s.cfg.append(f"sysbus.plant Eeprom {ee['size']} {str(ee['size'] > 2048).lower()}")
        for i, p in soft: g, k = pin(p); out.append(f"    {52+i} -> {g}@{k}")
        s.cfg += s.after
        b += "\nplant: Miscellaneous.SimPlant @ sysbus 0x5F000000\n" + "\n".join(out) + "\n"
        open(s.tmp + "/board.repl", "w").write(b)
    def _rest(s):
        time.sleep(1); return s.p.stdout.read1(4000)

    def start(s, sd=None):
        s.card = bool(sd)
        if sd: util.fat_card(s.tmp + "/sd.img", [(sd, s.sd_name)])
        s.platform(); m = s.m; f = s.tmp + "/fw.bin"; off = int(m["board"]["flash_offset"], 16); base = int(m["board"].get("flash", "0x08000000"), 16); shutil.copy(s.fw, f)
        open(s.tmp + "/blank.bin", "wb").write(b"\xff" * (512 << 10))
        env = {"HOME": s.tmp, "TMPDIR": s.tmp, "PATH": "/usr/bin", "DOTNET_BUNDLE_EXTRACT_BASE_DIR": s.tmp, "DOTNET_gcServer": "0"}
        s.log = open(s.tmp + "/renode.log", "w")
        s.p = subprocess.Popen([V + "/renode", "--console", "--disable-xwt", "--plain"], cwd=s.tmp, env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, preexec_fn=util.die_with_us)
        cmds = ["logLevel 3", *[f"include @{f}" for f in s.models], 'mach create "board"', "machine LoadPlatformDescription @board.repl", f"sysbus LoadBinary @blank.bin {base:#x}",
                f"sysbus LoadBinary @fw.bin {base + off:#x}", f"cpu VectorTableOffset {base + off:#x}", f"cpu PerformanceInMips {m['board'].get('mips', 30)}",
                f"sysbus.plant Uart 0 sysbus.{m['board']['serial']}"]
        if m["board"].get("lcd"): cmds.append(f"sysbus.plant Uart 1 sysbus.{m['board']['lcd']}")
        if m["board"].get("tmc"): cmds.append(f"sysbus.plant Tmc sysbus.{m['board']['tmc']}")
        if s.card: cmds.append(f"sysbus.{'spi1' if 'select' in s.m['sd'] else 'sdio'} Card @sd.img")
        s.cmd(*cmds, *s.cfg); s.sensors()
        if s.saved and os.path.exists(s.saved) and not s.blank: s.cmd(f"sysbus.plant EepromLoad @{s.saved}")
        s.ask()
    def cmd(s, *c): s.p.stdin.write(("\n".join(c) + "\n").encode()); s.p.stdin.flush()
    def ask(s):
        s.cmd("sysbus.plant State")
        while True:
            l = s.p.stdout.readline()
            if not l: raise SystemExit("Renode ended: " + open(s.tmp + "/renode.log").read()[-2000:])
            i = l.find(b"STATE {")
            if i < 0 or b'"t":' not in l:
                if l.strip() and not l.startswith(b"(board) "): s.log.write(l.decode(errors="replace")); s.log.flush()
                if b"There was an error" in l or b"Could not" in l or b"No such command" in l or b"Error E" in l: raise SystemExit("Renode: " + (l + s._rest()).decode(errors="replace"))
                continue
            s.st = json.loads(l[i+6:]); break
    def sensors(s):
        for h, x in s.heat.items():
            v = round(x.ratio() * 4095)
            if s.adc.get(h) != v: s.adc[h] = v; s.cmd(f"sysbus.{s.adcname} Set {s.m['heaters'][h]['adc']} {v}")
    def step(s):
        dt = .1 if s.quiet else s.dt; s.dt = min(.05, s.dt * 1.6)          # short steps right after a command, longer ones while it is busy
        s.cmd(f'emulation RunFor "{dt}"'); s.ask(); d = s.st["t"] - s.t; s.t = s.st["t"]
        for i, h in enumerate(s.heaters):
            if h in s.heat: s.heat[h].step(d, s.st["duty"][i])
        s.sensors(); s.buf += bytes.fromhex(s.st["rx"][0]); *l, s.buf = s.buf.split(b"\n")
        s.lines += [x.decode(errors="replace").strip() for x in l if x.strip()]
        if s.m["board"].get("lcd"): s.dwin(bytes.fromhex(s.st["rx"][1]))
    def now(s): return s.t
    def note(s): n, s.notes = s.notes, []; return n
    def send(s, b): s.quiet = False; s.dt = .004; s.cmd(f'sysbus.plant Send 0 "{b.hex()}"')
    def sample(s):
        ax, mot, end, hits = {}, {}, {}, []
        for i, a in enumerate(s.axes):
            c = s.m["axes"][a]; p, en, lost, hit, closed = s.st["ax"][i]; ax[a] = p / c["steps"]; mot[a] = bool(en)
            if "stop" in c: end[a] = bool(closed)
            if hit and s.shown.get(a) != hit: hits.append({"axis": a, "end": "min" if hit < 0 else "max", "mm": ax[a]})
            s.shown[a] = hit
        d = dict(zip(s.heaters, s.st["duty"]))
        return {"axes": ax, "lost_steps": [x[2] for x in s.st["ax"]], "motors": mot, "endstops": end, "hits": hits, "heaters": {h: {"temp": x.T, "duty": d[h]} for h, x in s.heat.items()}, "fans": {f: round(d[f], 1) for f in s.m.get("fans", {})}}
    def fault(s, target, type, at=None, **k):
        s.heat[target].fault(None if type == "ok" else type)
        if at is not None: s.heat[target].stuck = at
        s.sensors()
    def dwin(s, b):
        """the Ender 3 V2 screen: a serial display that is told what to draw. Its texts become 'screen' events."""
        s.lcd += b
        while b"\xcc\x33\xc3\x3c" in s.lcd:
            f, s.lcd = s.lcd.split(b"\xcc\x33\xc3\x3c", 1); i = f.find(b"\xaa")
            if i < 0 or len(f) < i + 2: continue
            f = f[i+1:]
            if f[0] == 0: s.cmd('sysbus.plant Send 1 "aa004f4bcc33c33c"')         # "are you there?" - "OK"
            elif f[0] == 0x11 and len(f) > 10:
                t = f[10:].decode("latin1").strip(); at = (f[6] << 8 | f[7], f[8] << 8 | f[9])
                if t and not re.fullmatch(r"[\d.\s:%/-]+", t) and s.texts[-12:].count(t) == 0: s.texts.append(t); s.notes.append({"kind": "screen", "text": t, "at": at})
    def stop(s):
        if s.p and s.p.poll() is None:
            try:
                if s.saved and s.blank and not os.path.exists(s.saved): os.makedirs(os.path.dirname(s.saved), exist_ok=True); s.cmd(f"sysbus.plant EepromSave @{s.tmp}/eeprom", "sysbus.plant State"); s.ask(); shutil.move(s.tmp + "/eeprom", s.saved)
                s.cmd("quit"); s.p.wait(10)
            except Exception: s.p.kill(); s.p.wait()
            shutil.copy(s.tmp + "/renode.log", s.out + "/emulator.log")
        shutil.rmtree(s.tmp, ignore_errors=True)

def run(machine, firmware, config, gcode, scenario, out, kind=Board):
    if config: raise SystemExit("the configuration is inside the firmware file; build one with it and give that as --firmware")
    out = os.path.abspath(out); core.prepare(out); sc = core.load("scenarios", scenario); fw = firmware or os.path.join(core.HERE, machine["firmware"])
    if not os.path.exists(fw) or not os.path.exists(V): raise SystemExit(f"{fw} or vendor/renode is missing: run fetch.sh renode marlin")
    b = kind(machine, os.path.abspath(fw), config, out); b.switch = sc.get("switch"); b.blank = sc.get("blank_eeprom", False)
    if "eeprom" in machine: b.saved = os.path.join(core.HERE, "vendor/state", hashlib.sha256(open(fw, "rb").read()).hexdigest()[:16] + ".eeprom")      # what the firmware's first start (scenario "boot") leaves
    if machine["board"].get("ready"): b.ready = machine["board"]["ready"]
    try: return core.Runner(b, sc, core.gcode_for(machine, sc, gcode), out).go()
    finally: b.stop() if os.path.exists(b.tmp) else None
