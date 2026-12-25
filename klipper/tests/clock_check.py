"""The simulated clock must stand still while any thread of a program works, also a helper thread that was woken by a lock.
(klippy reads print files in such a thread. Before this was counted, a busy computer made it up to a second late.)
python3 tests/clock_check.py OUTDIR"""
import os, subprocess, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / 'sim'))
from engines import klipper     # noqa: E402
import physics      # noqa: E402
PROGRAM = '''
import os, queue, select, socket, threading, time
s = socket.socket(socket.AF_UNIX); s.connect('control.sock'); now = lambda: time.clock_gettime(time.CLOCK_MONOTONIC_RAW)
q = queue.Queue(); r, w = os.pipe()
def helper():
    while (n := q.get()):
        end = time.perf_counter() + n
        while time.perf_counter() < end: pass
        os.write(w, b'.')
threading.Thread(target=helper, daemon=True).start(); p = select.poll(); p.register(r, select.POLLIN)
for n in (.05, .3, .6):
    select.poll().poll(200); t = now(); q.put(n); got = p.poll(5000); d = now() - t; os.read(r, 1) if got else None
    print('%g %.6f' % (n, d), flush=True)
t = now(); p.poll(1500); print('wait %.6f' % (now() - t), flush=True); q.put(0); s.sendall(b'quit\\n')
'''
out = Path(sys.argv[1]).resolve(); (out / 'dev').mkdir(parents=True, exist_ok=True); m = klipper.load_machine('printrbot-play'); bad = 0
for x in m['mcu']:
    x['firmware'] = os.path.relpath(ROOT / 'firmware/klipper' / x['firmware'], out); x['link'] = 'dev/' + x['name']
(out / 'machine.conf').write_text('\n'.join(physics.world_lines(m)) + '\n')
w = subprocess.Popen([str(klipper.RUNTIME / 'world'), 'machine.conf', 'clock.shm', 'control.sock', 'events.jsonl'], cwd=out, stdout=subprocess.PIPE); w.stdout.readline()
try:
    p = subprocess.run([str(klipper.RUNTIME / 'venv/bin/python'), '-c', PROGRAM], cwd=out, env={'PATH': '/usr/bin:/bin', 'LD_PRELOAD': str(klipper.RUNTIME / 'shim.so'), 'SIMTIME_SHM': 'clock.shm'}, capture_output=True, text=True, timeout=60)
    rows = [l.split() for l in p.stdout.split('\n') if l]; assert len(rows) == 4, p.stderr[-400:]
    for n, d in rows:
        ok = abs(float(d) - 1.5) < .01 if n == 'wait' else float(d) < .002; bad += not ok
        print('  %s %s: %s s of simulated time' % ('good' if ok else 'BAD ', 'an ordinary wait of 1.5 s' if n == 'wait' else 'a helper thread works for %s s' % n, d))
except (AssertionError, subprocess.TimeoutExpired) as e:
    bad = 1; print('  BAD  the program did not finish: %s' % e)
finally:
    w.kill(); w.wait()
print('%s clock' % ('BAD' if bad else 'GOOD')); sys.exit(bad > 0)
