"""Plays a scenario against a running klippy, as a user would: over Klipper's API socket.

Runs inside the virtual clock (LD_PRELOAD=shim.so), started by engines/klipper.py in the run's
folder with a job file: python drive.py job.json. It also starts klippy itself, so that virtual
time cannot run ahead while klippy is still loading.
"""
import json, mmap, os, re, select, signal, socket, struct, subprocess, sys, time

job = json.load(open(sys.argv[1]))
now = lambda: time.clock_gettime(time.CLOCK_MONOTONIC_RAW) - 1000.0     # the virtual clock, 0 = power on
_nofd = select.poll()
_clock = mmap.mmap(os.open(job['shm'], os.O_RDWR), 0)       # sim/world/vt.h


class Ended(Exception):
    'the simulated world has stopped (a halted processor): its clock stands still, so no wait in it would ever end'


def alive():
    if struct.unpack_from('I', _clock, 24)[0]:              # vt_shm.stop
        raise Ended


def vsleep(s):
    alive(); _nofd.poll(max(1, int(s * 1000))); alive()


class World:
    'control socket of sim/world'
    def __init__(self, path):
        self.s = socket.socket(socket.AF_UNIX); self.s.connect(path); self.b = b''; self.final = None
        self.p = select.poll(); self.p.register(self.s, select.POLLIN)

    def line(self):
        while b'\n' not in self.b:
            self.p.poll(-1); d = self.s.recv(65536)
            if not d:
                raise Ended
            self.b += d
        r, self.b = self.b.split(b'\n', 1); r = r.decode()
        if '"barriers"' in r:           # its last words, whatever was asked
            self.final = json.loads(r)
        return r

    def ask(self, line):
        try:
            self.s.sendall(line.encode() + b'\n'); r = self.line()
        except OSError:
            raise Ended from None
        if self.final:
            raise Ended
        return r

    def event(self, kind, **kw):
        try:
            self.s.sendall(b'event ' + json.dumps({'kind': kind, **kw}).encode() + b'\n')
        except OSError:                 # it has ended; the next wait says so
            pass

    def end(self):
        'stops it, if it still runs, and returns the last state it reported'
        try:
            self.s.sendall(b'quit\n')
        except OSError:
            pass
        try:
            while not self.final:
                self.line()
        except (OSError, Ended):
            pass
        return self.final or {}

    def state(self):
        return json.loads(self.ask('state'))


class Klippy:
    'Klipper API server (docs/API_Server.md)'
    def __init__(self, path, world):
        self.path, self.world, self.s, self.b, self.n, self.out, self.answers = path, world, None, b'', 0, [], {}

    def connect(self, timeout=60):
        end = now() + timeout
        while self.s is None:
            try:
                s = socket.socket(socket.AF_UNIX); s.connect(self.path); self.s = s
            except OSError:
                s.close()
                if proc.poll() is not None or now() > end:
                    return False
                vsleep(.1)
        self.p = select.poll(); self.p.register(self.s, select.POLLIN)
        self.call('gcode/subscribe_output', {'response_template': {'out': 1}})
        return True

    def _read(self, ms):
        alive(); got = self.p.poll(ms); alive()
        if not got:
            return
        d = self.s.recv(1 << 16)
        if not d:
            raise ConnectionError('klippy closed its socket')
        *msgs, self.b = (self.b + d).split(b'\x03')
        for m in msgs:
            m = json.loads(m)
            if 'out' in m:
                t = m['params']['response']; self.out.append((now(), t)); self.world.event('serial', dir='from', text=t[:400])
            elif 'id' in m:
                self.answers[m['id']] = m

    def send(self, method, params=None):
        self.n += 1
        self.s.sendall(json.dumps({'id': self.n, 'method': method, 'params': params or {}}).encode() + b'\x03')
        return self.n

    def wait(self, i, timeout):
        end = now() + timeout
        while i not in self.answers:
            left = end - now()
            if left <= 0:
                raise TimeoutError('no answer from klippy within %g s' % timeout)
            self._read(int(left * 1000) + 1)
        return self.answers.pop(i)

    def call(self, method, params=None, timeout=30):
        a = self.wait(self.send(method, params), timeout)
        if 'error' in a:
            raise RuntimeError(a['error'].get('message', str(a['error'])))
        return a['result']

    def status(self, *objs):
        return self.call('objects/query', {'objects': {o: None for o in objs}})['status']

    def info(self):
        return self.call('info')


res = {'checks': [], 'notes': [], 'lines_total': None, 'lines_read': None}


def check(name, ok, detail=''):
    res['checks'].append({'check': name, 'ok': bool(ok), 'detail': str(detail)[:600], 't': round(now(), 3)})
    world.event('serial', dir='check', text='%s: %s %s' % ('good' if ok else 'BAD', name, str(detail)[:200]))
    return ok


class Stop(Exception):
    pass


def fill(v):
    if isinstance(v, str):
        for k, x in job['vars'].items():
            v = v.replace('{%s}' % k, str(x))
    return v


def gcode(script, timeout):
    world.event('serial', dir='to', text=script)
    k.call('gcode/script', {'script': script}, timeout)


def do_ready(a):
    if not k.s and not k.connect():
        check('klippy starts', False, 'klippy ended or did not open its API socket'); raise Stop
    end = now() + a.get('timeout', 90)
    while 1:
        i = k.info()
        if i['state'] != 'startup' or now() > end:
            break
        vsleep(.25)
    msg = ' '.join(i.get('state_message', '').split())
    want = a.get('state', 'ready')
    res['state'] = i['state']; res['state_message'] = msg
    if not check('klippy is "%s"' % want, i['state'] == want and re.search(a.get('match', ''), msg), '%s: %s' % (i['state'], msg)):
        raise Stop


def do_gcode(a):
    s = fill(a['script']); want = a.get('error')
    try:
        gcode(s, a.get('timeout', 900)); err = None
    except (RuntimeError, TimeoutError) as e:
        err = str(e)
    name = a.get('name', s.split('\n')[0][:60])
    if want:
        ok = check('%s is refused' % name, err and re.search(want, err), err or 'it was accepted')
    else:
        ok = check(name, err is None, err or 'done')
    if not ok and not a.get('go_on'):
        raise Stop


def do_start(a):
    'send without waiting for the end'
    s = fill(a['script']); world.event('serial', dir='to', text=s); res.setdefault('_ids', []).append(k.send('gcode/script', {'script': s}))


def do_sleep(a):
    end = now() + a['s']
    while now() < end:
        vsleep(min(1, end - now()))


def do_world(a):
    r = world.ask(fill(a['command'])); world.event('serial', dir='fault', text=fill(a['command']))
    if r.startswith('error'):
        check('simulator command', False, r); raise Stop


def do_until_temp(a):
    h, end = fill(a['heater']), now() + a.get('timeout', 900)
    while 1:
        t = world.state()['heaters'][h]['temp']
        if t >= fill_num(a['above']):
            return
        if now() > end or k.info()['state'] != 'ready':
            check('%s gets to %s C' % (h, a['above']), False, '%.1f C, klippy %s' % (t, k.info()['state_message'])); raise Stop
        vsleep(.5)


def fill_num(v):
    return float(fill(v)) if isinstance(v, str) else v


def do_temp(a):
    h = fill(a['heater']); t = world.state()['heaters'][h]['temp']; want = fill_num(a['is']); tol = a.get('tol', 5)
    s = k.status('extruder' if h == 'extruder' else h)
    said = list(s.values())[0].get('temperature')
    check('real temperature of %s' % h, abs(t - want) <= tol, 'really %.1f C, klippy says %s, wanted %.0f +-%g' % (t, said, want, tol))


def do_stays_below(a):
    h = fill(a['heater']); m = world.state()['heaters'][h]['max']; check('%s never got above %g C' % (h, a['max']), m <= a['max'], 'highest %.1f C' % m)


def do_overshoot(a):
    h = fill(a['heater']); m = world.state()['heaters'][h]['max']; w = fill_num(a['is']); check('%s does not overshoot by more than %g C' % (h, a['by']), m <= w + a['by'], 'wanted %.0f, highest %.1f C' % (w, m))


def do_position(a):
    'where the simulated axes really are, against where klippy believes they are'
    st = world.state(); th = k.status('toolhead', 'motion_report')['toolhead']; p = th['position']
    out, ok = [], True
    for i, n in enumerate('xyz'):
        if n in a.get('axes', 'xyz'):
            real = st['nozzle_gap'] if n == 'z' else st['axes'][n]['pos']; tol = a.get('tol', 0.15)
            tol = a.get('tol_z', tol) if n == 'z' else tol
            good = abs(real - p[i]) <= tol and (n in th['homed_axes'] or not a.get('homed', True)); ok &= good
            out.append('%s really %.3f, klippy %.3f%s' % (n, real, p[i], '' if n in th['homed_axes'] else ' (not homed)'))
    check('axes are where klippy thinks', ok, '; '.join(out))


def do_homed(a):
    h = k.status('toolhead')['toolhead']['homed_axes']; check('homed axes "%s"' % a['axes'], h == a['axes'], 'klippy says "%s"' % h)


def do_shutdown(a):
    'klippy must stop by itself within `within` seconds'
    t0 = now(); end = t0 + a['within']
    while now() < end:
        i = k.info()
        if i['state'] in ('shutdown', 'error'):
            m = ' '.join(i['state_message'].split()); res['state'], res['state_message'] = i['state'], m
            check(a.get('name', 'the firmware stops'), re.search(a.get('match', ''), m), 'after %.1f s: %s' % (now() - t0, m)); return
        vsleep(.25)
    check(a.get('name', 'the firmware stops'), False, 'nothing happened in %g s' % a['within']); raise Stop


def do_heaters_off(a):
    vsleep(a.get('after', 1)); s = world.state()['heaters']; on = {n: h['on'] for n, h in s.items() if h['watts'] and h['on'] > 0}
    check('all heaters are off', not on, on or 'yes')


def note(t):
    res.setdefault('notes', []).append(t)


def do_motors_off(a):
    'at once, or, where the end macro leaves that to [idle_timeout], when that has run out'
    def on():
        return [n for n, m in world.state()['motors'].items() if m['on']]
    left = on(); how = 'yes'
    if left:
        t = full = float(k.status('configfile')['configfile']['settings'].get('idle_timeout', {}).get('timeout', 600)); t0 = now()
        if t > 120:                 # same mechanism, shorter wait
            t = 20.; gcode('SET_IDLE_TIMEOUT TIMEOUT=20', 30)
        while on() and now() < t0 + t + 30:
            vsleep(5)
        how = '%s stayed on after the end macro; idle_timeout, set to %g s for this test, switched them off after %.0f s; the config says %g s' % (', '.join(left), t, now() - t0, full); left = on()
        note('motors ' + how)
    check('all motors are off', not left, left or how)


def lines_at(path, pos):
    d = open(path, 'rb').read(); total = len(d.splitlines()); return total, len(d[:pos].splitlines())


def do_print(a):
    f = job['gcode']; name = os.path.basename(f); how = a.get('how', 'file'); vs = 'virtual_sdcard'
    try:
        if how == 'card':
            for c in ('M21', 'M20', 'M23 ' + name, 'M24'):
                gcode(c, 60)
        else:
            gcode('SDCARD_PRINT_FILE FILENAME=' + name, 60)
    except RuntimeError as e:
        check('the print starts', False, e); raise Stop
    end, pos, last, paused, msg = now() + a.get('timeout', 7200), 0, None, False, None
    total, _ = lines_at(f, 0); res['lines_total'] = total
    pause_at = a.get('pause_at')
    while 1:
        s = k.status(vs, 'print_stats', 'display_status', 'webhooks'); ps = s['print_stats']
        pos = max(pos, s[vs]['file_position'] or 0); st = ps['state']
        m = s.get('display_status', {}).get('message')
        if m != msg:
            msg = m; world.event('screen', text=m or '')
        if st != last:
            world.event('screen', text='print: ' + st); last = st
        if s['webhooks']['state'] != 'ready':
            check('the print runs to its end', False, 'klippy stopped: %s' % ' '.join(s['webhooks']['state_message'].split())); break
        if pause_at is not None and not paused and s[vs]['progress'] >= pause_at and st == 'printing':
            paused = True; do_pause(a)
            if a.get('leave'):              # the steps that follow look at the paused printer
                return
        if a.get('cancel_at') is not None and s[vs]['progress'] >= a['cancel_at'] and st == 'printing':
            gcode('CANCEL_PRINT', 300); s = k.status('print_stats'); check('CANCEL_PRINT ends the print', s['print_stats']['state'] in ('cancelled', 'standby'), s['print_stats']['state']); return
        if st in ('complete', 'cancelled', 'error', 'standby') and not (st == 'standby' and now() < end - a.get('timeout', 7200) + 2):
            check('the print runs to its end', st == 'complete', '%s %s after %.0f s, filament %.1f mm' % (st, ps.get('message', ''), ps['total_duration'], ps['filament_used'])); break
        if now() > end:
            check('the print runs to its end', False, 'still %s' % st); break
        vsleep(.5)
    res['lines_read'] = lines_at(f, pos)[1] if pos else 0
    if res['checks'][-1]['ok']:
        gcode('M400', 120); vsleep(1)       # the last moves are still in the queue when the file is done
        res['lines_read'] = lines_at(f, pos)[1]
    else:
        raise Stop


def do_pause(a):
    before = world.state(); gcode('PAUSE', 300); gcode('M400', 120); vsleep(1)      # its parking moves
    s = k.status('print_stats', 'pause_resume'); check('PAUSE pauses', s['pause_resume']['is_paused'] and s['print_stats']['state'] == 'paused', s['print_stats']['state'])
    p = k.status('gcode_move', 'virtual_sdcard'); w = world.state(); vsleep(a.get('pause_s', 20)); w2 = world.state(); q = k.status('virtual_sdcard')
    check('nothing moves while paused', all(abs(w['axes'][n]['pos'] - w2['axes'][n]['pos']) < 1e-6 for n in w['axes']) and p['virtual_sdcard']['file_position'] == q['virtual_sdcard']['file_position'], 'file position %d' % q['virtual_sdcard']['file_position'])
    said = k.status(*[n for n, h in w2['heaters'].items() if h['watts']]); hot = {n: w2['heaters'][n]['temp'] for n, v in said.items() if v.get('target')}
    note('while paused the nozzle stands %.2f mm above the bed, heating: %s' % (w2['nozzle_gap'], ', '.join('%s %.0f C' % x for x in hot.items()) or 'nothing'))
    if a.get('leave'):
        return
    gcode('RESUME', 300); vsleep(1); s = k.status('print_stats'); check('RESUME goes on', s['print_stats']['state'] in ('printing', 'complete'), s['print_stats']['state'])


def do_last_line(a):
    'the marker in the last line of the file must have been carried out'
    want = a['text']; vsleep(1); check('the last line of the file was carried out', any(want in t for _, t in k.out), 'looked for "%s" in klippy\'s answers' % want)


def do_answers(a):
    want = fill(a['match']); hit = [t for _, t in k.out if re.search(want, t)]; check(a.get('name', 'klippy answers /%s/' % want), hit, hit[-1] if hit else 'last answers: %s' % [t for _, t in k.out[-3:]])


def do_status(a):
    'a value klippy itself reports, e.g. object = "extruder", field = "target"'
    v = k.status(a['object']).get(a['object'], {}).get(a['field'])
    ok = v is not None and (v == a['is'] if 'is' in a else True) and (v <= a['max'] if 'max' in a else True) and (v >= a['min'] if 'min' in a else True)
    check(a.get('name', '%s %s' % (a['object'], a['field'])), ok, 'klippy says %s' % v)


def do_expect_true(a):
    'a value inside the simulated world, e.g. axes.x.lost_mm < 0.1'
    v = world.state()
    for p in a['value'].split('.'):
        v = v[int(p)] if isinstance(v, list) else v[p]
    ok = (v <= fill_num(a['max']) - a.get('less', 0) if 'max' in a else True) and (v >= a['min'] if 'min' in a else True)
    check(a.get('name', a['value']), ok, v)


def start_klippy():
    env = dict(os.environ); env.pop('SIMTIME_PID', None)
    procs = []
    for cmd, extra in job['programs']:
        e = dict(env); e.update(extra); log = open(cmd[-1] if False else extra.get('_log', 'program.log'), 'ab')
        p = subprocess.Popen(cmd, env=e, stdin=subprocess.DEVNULL, stdout=log, stderr=log); procs.append(p)
        shm = mmap.mmap(os.open(job['shm'], os.O_RDWR), 0)
        while p.poll() is None:         # until it has joined the virtual clock; select() really waits
            if any(struct.unpack_from('i', shm, 32 + 32 * i + 12)[0] == p.pid for i in range(64)):
                break
            select.select([], [], [], .005)
    return procs


world = World(job['control']); k = Klippy(job['api'], world); proc = None
try:
    procs = start_klippy(); proc = procs[-1]
    if job.get('hold'):
        print('running', flush=True)
        while proc.poll() is None and not os.path.exists('stop'):
            if os.path.exists('inject'):            # a fault from outside, e.g. "sensor extruder open"
                lines = open('inject').read().split('\n'); os.unlink('inject')
                for l in filter(None, map(str.strip, lines)):
                    print('inject: %s -> %s' % (l, world.ask(l)), flush=True); world.event('serial', dir='fault', text=l)
            vsleep(.25)
    for step in job['steps']:
        globals()['do_' + step['do']]({x: y for x, y in step.items() if x != 'do'})
except Stop:
    pass
except Ended:
    res['world_ended'] = True
except (ConnectionError, TimeoutError, RuntimeError) as e:
    check('scenario', False, '%s: %s' % (type(e).__name__, e))
try:
    res['end_state'] = k.info() if k.s else None
    if k.s and res['end_state']['state'] == 'ready':
        res['klippy_end'] = k.status('toolhead', 'webhooks', 'print_stats')
except Ended:
    res['world_ended'] = True
except Exception as e:
    res['notes'].append('at the end: %s' % e)
for p in procs[::-1]:
    p.send_signal(signal.SIGINT if p is proc else signal.SIGTERM)
for p in procs:
    for _ in range(400):
        if p.poll() is not None:
            break
        select.select([], [], [], .01)
    else:
        p.kill()
res['answers'] = [[round(t, 3), x] for t, x in k.out]
res['world'] = world.end()
json.dump(res, open('result.json', 'w'), indent=1)
