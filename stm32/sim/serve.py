"""sim serve MACHINE: keep the real firmware running and reachable, for testing a program that talks to the printer.
One line of JSON on stdout when it is ready ({"url", "apiKey", ...}); after that one JSON command a line on stdin, one JSON answer a line on stdout:
  {"cmd":"state"}                      what the simulated machine really does (axes, heaters, motors), not what it says
  {"cmd":"tick","s":5}                 answer after that many simulated seconds
  {"cmd":"press","turns":-1}           a person at the printer: turn the knob, press it
  {"cmd":"gcode","line":"M601"}        a line over the USB serial plug
  {"cmd":"fault","target":"nozzle","type":"open"}
  {"cmd":"screen","name":"x"}          picture of the screen
  {"cmd":"quit"}
Only 127.0.0.1 can reach it, and the emulated printer can reach nothing (restrict=on)."""
import json, os, re, select, socket, sys
import core

def free_port():
    with socket.socket() as c: c.bind(("127.0.0.1", 0)); return c.getsockname()[1]

def serve(name, firmware, out, port):
    m = core.load("machines", name)
    if m["engine"] != "mini404": raise SystemExit("only the Prusa MINI has a network interface of its own; the serial machines have none")
    sys.path.insert(0, os.path.join(core.HERE, "sim", "engines")); import mini404
    os.environ.setdefault("SIM_WALL", "86400"); out = os.path.abspath(out); core.prepare(out)
    empty = os.path.join(out, "readme.txt"); open(empty, "w").write("simulated stick\n")
    b = mini404.Mini(m, os.path.abspath(firmware or os.path.join(core.HERE, m["firmware"])), None, out); b.net = port or free_port()
    r = core.Runner(b, {"name": "serve"}, empty, out); r.state = {}; r.stopped = ""; b.stickname = "README.TXT"
    say = lambda **k: print(json.dumps(k), flush=True)
    try:
        b.start(sd=empty); r.do({"do": "boot"}); b.first_start(r); r.shot("start")
        key = {x.group()[:-1].decode() for x in re.finditer(rb"(?<![0-9A-Za-z])[0-9A-Za-z]{15}\x00", open(b.tmp + "/Prusa_Mini_eeprom.bin", "rb").read())}
        if len(key) != 1: raise SystemExit(f"{len(key)} PrusaLink keys in the EEPROM, wanted 1")
        say(ready=True, url=f"http://127.0.0.1:{b.net}", apiKey=key.pop(), user="maker", firmware=os.path.basename(b.fw), level="A", out=out, retract_after_print=m.get("retract_after_print", 0))
        buf = b""; nf = 0
        while True:
            while b"\n" not in buf:
                if select.select([0], [], [], 0)[0]:
                    x = os.read(0, 65536)
                    if not x: return 0
                    buf += x
                else: r.tick()
            l, buf = buf.split(b"\n", 1); c = json.loads(l); k = c["cmd"]
            if k == "quit": return 0
            try:
                if k == "tick": r.run_for(c.get("s", 1))
                elif k == "press": b.click(r, c.get("turns", 0))
                elif k == "gcode": r.line(c["line"], c.get("timeout", 60), wait=c.get("wait", True))
                elif k == "fault": b.fault(c["target"], c["type"])
                elif k == "screen": r.shot(c["name"])
                elif k != "state": raise core.Failed(f"unknown command {k}")
                r.tick(True); say(ok=True, t=round(r.t, 2), faults=r.faults, **r.state)
            except core.Failed as e: say(ok=False, error=str(e))
    finally: r.f.close(); b.stop()
