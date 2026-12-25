"""Klipper engine: run(machine, firmware, config, gcode, scenario, out) -> exit code (0 = all checks good).

What runs: the firmware file of the board on a simulated processor (sim/world, C), the unmodified
klippy, and the machine around them. See README.md for the levels and the limits.
"""
import json, os, re, shutil, signal, subprocess, sys, time, tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'sim'))
import klipper_config, physics      # noqa: E402

RUNTIME = Path(os.environ.get('KLIPPER_SIM_RUNTIME', ROOT / 'runtime'))


# The first program of a run gets a computer of its own: no network, a neutral name, and a /dev that holds nothing but
# null, zero, full, random, urandom and terminals made by the run itself. A real serial port does not exist in there.
# $1 = an empty folder to build it in. Used by live.py too.
OWN_DEV = '''d=$1; shift
mkdir "$d" && mount -t tmpfs -o mode=755 none "$d" && mkdir "$d/pts" "$d/shm" || exit 1
for f in null zero full random urandom; do : > "$d/$f" && mount --bind "/dev/$f" "$d/$f" || exit 1; done
mount -t devpts -o newinstance,ptmxmode=0666,mode=0620 none "$d/pts" && ln -s pts/ptmx "$d/ptmx" || exit 1
ln -s /proc/self/fd "$d/fd"; ln -s fd/0 "$d/stdin"; ln -s fd/1 "$d/stdout"; ln -s fd/2 "$d/stderr"
mount --move "$d" /dev && rmdir "$d" || exit 1
'''


def alone(out):
    '''(prefix that gives a program a computer of its own, own network?, own /dev?). Where the system forbids namespaces the
    prefix is shorter or empty, and sim/world/shim.c is what keeps klippy away from devices'''
    sh = ['sh', '-c']
    for p, dev in ((['unshare', '--map-root-user', '-n', '-u', '-m', *sh, 'hostname simulator\n' + OWN_DEV + 'exec "$@"', 'sh', str(out / '.dev')], True),
                   (['unshare', '--map-current-user', '-n', '-u', '--keep-caps', *sh, 'hostname simulator; exec "$@"', 'sh'], False)):
        try:
            if subprocess.run(p + ['true'], capture_output=True).returncode == 0:
                return p, True, dev
        except OSError:
            pass
    return [], False, False


def load_machine(name):
    p = Path(name) if name.endswith('.toml') else ROOT / 'machines' / (name + '.toml')
    if not p.exists():
        raise SystemExit('no machine "%s"; there are: %s' % (name, ', '.join(sorted(x.stem for x in (ROOT / 'machines').glob('*.toml')))))
    m = tomllib.loads(p.read_text()); m['_name'] = p.stem
    return m


def load_scenario(name):
    p = Path(name) if name.endswith('.toml') else ROOT / 'scenarios' / (name + '.toml')
    if not p.exists():
        raise SystemExit('no scenario "%s"; there are: %s' % (name, ', '.join(sorted(x.stem for x in (ROOT / 'scenarios').glob('*.toml')))))
    s = tomllib.loads(p.read_text()); s['_name'] = p.stem
    return s


def run(machine, firmware=None, config=None, gcode=None, scenario='boot', out='run', as_given=False, speed=0, live=False, keep=False):
    m = load_machine(machine) if isinstance(machine, str) else machine
    sc = load_scenario(scenario) if isinstance(scenario, str) else scenario
    out = Path(out).resolve()
    if config and Path(config).resolve().is_relative_to(out):
        raise SystemExit('the config folder %s lies in the output folder, which is emptied first: choose another --out' % config)
    if gcode:
        gcode = printable(gcode)
    if out.exists() and any(out.iterdir()):
        if not (out / 'summary.json').exists() and not (out / 'job.json').exists():
            raise SystemExit('%s is not empty and not an earlier run' % out)
        shutil.rmtree(out)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'job.json').write_text('{}\n')       # marks the folder as a run's, also when the config is refused below
    (out / 'dev').mkdir()
    for need in (RUNTIME / 'world', RUNTIME / 'shim.so', RUNTIME / 'venv/bin/python', RUNTIME / 'klipper/klippy/klippy.py'):
        if not need.exists():
            raise SystemExit('%s is missing: run ./setup.sh first' % need)
    for c in sc.get('change', []):          # a machine that differs from its machine file in one value
        hit = [x for x in m[c['kind']] if x['name'] == c['name']] if 'name' in c else [m[c['kind']]]
        hit[0][c['key']] = c['value']
    for c in sc.get('add', []):             # something more wired to a pin, e.g. {kind = "fan", name = "light", pin = "PE6"}
        m.setdefault(c['kind'], []).append({k: v for k, v in c.items() if k != 'kind'})
    if sc.get('no_completion'):
        m.pop('completion', None)
    if not m.get('mcu'):
        raise SystemExit('machine file has no [[mcu]]')
    conf = klipper_config.prepare(m, config, out, ROOT, RUNTIME, as_given or sc.get('as_given', False), live, sc.get('extra_cfg', '')); gdir = conf['gcodes']
    if sc.get('firmware') and not firmware:
        firmware = ROOT / sc['firmware']
    for x in m['mcu']:
        fw = Path(firmware) if firmware and x is m['mcu'][0] else ROOT / 'firmware' / 'klipper' / x['firmware']
        if not fw.exists():
            raise SystemExit('no firmware file %s' % fw)
        x['firmware'] = os.path.relpath(fw.resolve(), out); x['link'] = 'dev/' + x['name']
    (out / 'machine.conf').write_text('\n'.join(physics.world_lines(m)) + '\n')
    pr = m.get('print', {})
    if 'bed_max' in sc:                     # a test that is not about the bed need not wait for 100 C
        pr['bed_temp'] = min(pr.get('bed_temp', 0), sc['bed_max'])
    var = {'nozzle': pr.get('nozzle', 200), 'bed_temp': pr.get('bed_temp', 0), **{k: v for k, v in sc.get('vars', {}).items()}, **m.get('vars', {})}
    steps = []
    for s in sc['step']:
        if s.get('needs') and not any(h['name'] == s['needs'] for h in m.get('heater', [])):
            continue
        if s['do'] == 'prepare':
            steps += [{'do': 'gcode', 'script': g, 'name': 'before the print: ' + g} for g in pr.get('prepare', [])]
            continue
        s = dict(s); s.pop('needs', None); steps.append(s)
    job = {'control': 'control.sock', 'shm': 'clock.shm', 'api': 'klippy.sock', 'vars': var, 'steps': steps, 'hold': live, 'programs': []}
    if any(s['do'] == 'print' for s in steps):
        if gcode:
            g = gcode
        else:
            import make_gcode
            g = make_gcode.square(m, **sc.get('gcode', {})).encode()
        if sc.get('last_line'):
            g = g.rstrip(b'\n') + b'\n' + sc['last_line'].encode() + (b'\n' if sc.get('last_newline') else b'')
        (gdir / 'test.gcode').write_bytes(g); job['gcode'] = os.path.relpath(gdir / 'test.gcode', out)
    elif gcode:
        conf['notes'].append('--gcode was not used: scenario "%s" prints nothing' % sc['_name'])
    kl = os.path.relpath(RUNTIME / 'klipper', out)
    env = {'PATH': '/usr/bin:/bin', 'HOME': str(out / 'home'), 'LANG': 'C.UTF-8', 'PYTHONUNBUFFERED': '1', 'PYTHONFAULTHANDLER': '1',
           'GIT_DIR': '/nonexistent',      # klippy asks git for its version at the start; on a busy disk simulated time would run out meanwhile
           'SIMTIME_SHM': str(out / 'clock.shm'),
           'SIMTIME_PORTS': ':'.join(str(out / 'dev' / x['name']) for x in m['mcu'] + m.get('linux_mcu', []))}      # the only devices klippy may open
    (out / 'host-temp').write_text('45000\n'); env['SIMTIME_HOSTTEMP'] = str(out / 'host-temp')
    py = str(RUNTIME / 'venv/bin/python')
    for x in m.get('linux_mcu', []):
        job['programs'].append([[str(ROOT / 'firmware/klipper' / x['firmware']), '-I', 'dev/' + x['name']], {'SIMTIME_LINUXMCU': '1', '_log': x['name'] + '.log'}])
    job['programs'].append([[py, kl + '/klippy/klippy.py', 'config/printer.cfg', '-l', 'klippy.log', '-a', 'klippy.sock', '-I', 'klippy.tty'], {'_log': 'klippy.out'}])
    (out / 'job.json').write_text(json.dumps(job, indent=1))
    t0 = time.time(); own, no_net, own_dev = alone(out); conf.update(no_network=no_net, own_devices=own_dev)
    if not live:
        def stop(*_):
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM, stop)     # `timeout sim run ...` leaves nothing running behind
    werr = open(out / 'world.log', 'wb')
    world = subprocess.Popen([*own, str(RUNTIME / 'world'), 'machine.conf', 'clock.shm', 'control.sock', 'events.jsonl', str(speed)], cwd=out, stdout=subprocess.PIPE, stderr=werr, env={'PATH': '/usr/bin:/bin', **{k: v for k, v in os.environ.items() if k in ('USBDBG', 'SIM_EVERY')}}, start_new_session=True)
    if world.stdout.readline() != b'ready\n':
        world.wait(); raise SystemExit('the simulator did not start: ' + (out / 'world.log').read_text())
    lim = float(os.environ.get('KLIPPER_SIM_WALL_LIMIT', 0 if live else 1500)) or None
    if own_dev:         # klippy lives on the same computer as the boards
        own = ['nsenter', '-t', str(world.pid), '-U', '-n', '-u', '-m', '--preserve-credentials', 'sh', '-c', 'cd "$1" && shift && exec "$@"', 'sh', str(out)]
    drv = subprocess.Popen([*own, py, str(ROOT / 'sim/drive.py'), 'job.json'], cwd=out, env={**env, 'LD_PRELOAD': str(RUNTIME / 'shim.so')}, stdout=open(out / 'driver.log', 'wb'), stderr=subprocess.STDOUT, start_new_session=True)
    if live:
        return m, out, world, drv, conf
    cut = finish(world, drv, lim)
    return summary(m, sc, out, conf, time.time() - t0, cut)


def printable(path):
    'the bytes of a print file, or an end with the reason: an empty file would "print" well'
    try:
        d = Path(path).read_bytes()
    except OSError as e:
        raise SystemExit('--gcode %s: %s' % (path, e.strerror)) from None
    if not any(l.split(b';')[0].strip() for l in d.splitlines()):
        raise SystemExit('--gcode %s: there is no command in this file' % path)
    return d


def finish(world, drv, limit=None, grace=20):
    '''waits for the end of a run and leaves no process behind. The simulator going away first (a processor that
    stopped, a crash) ends the rest within `grace` seconds. Returns why it had to be cut short, or None.'''
    t0 = time.time(); gone = None; why = None
    try:
        while drv.poll() is None:
            t = time.time()
            if gone is None and world.poll() is not None:
                gone = t
            if gone and t - gone > (1 if world.returncode else grace):       # after a crash nothing will tell the driver
                why = 'the simulator ended and the scenario did not follow'; break
            if limit and t - t0 > limit:
                why = 'stopped after %.0f s, the limit for one run (KLIPPER_SIM_WALL_LIMIT)' % limit; break
            time.sleep(.05)
        else:
            world.wait(30)
    except subprocess.TimeoutExpired:
        why = 'the simulator did not end'
    except KeyboardInterrupt:
        why = 'stopped from outside'
    for kill in (lambda: os.killpg(drv.pid, signal.SIGKILL), world.kill):      # klippy is in the driver's group
        try:
            kill()
        except ProcessLookupError:
            pass
    drv.wait(); world.wait()
    if world.returncode < 0 and not (why or '').startswith('stopped'):
        why = 'the simulator crashed (%s)' % signal.Signals(-world.returncode).name
    return why


def world_fault(out):
    'why the simulator itself gave up, or None'
    for l in open(out / 'events.jsonl'):
        if '"what":"simulator"' in l:
            try:
                e = json.loads(l); return '%.1f s, %s: %s' % (e['t'], e.get('board', 'all'), e['text'])
            except ValueError:
                pass


def summary(m, sc, out, conf, wall, cut=None):
    r = {}
    try:
        r = json.loads((out / 'result.json').read_text())
    except (OSError, ValueError):
        r = {'checks': [], 'world': {}}; cut = cut or 'the scenario did not finish'
    died = world_fault(out)
    if died or cut or r.get('world_ended'):
        r['checks'].insert(0, {'check': 'the simulation runs to its end', 'ok': False, 'detail': '; '.join(filter(None, (died, cut, (out / 'world.log').read_text()[-500:].strip(), '' if died else (out / 'driver.log').read_text()[-1500:].strip())))})
    w = r.get('world', {}); events = []
    for l in open(out / 'events.jsonl'):
        try:
            events.append(json.loads(l))
        except ValueError:
            pass
    faults = [e for e in events if e['kind'] == 'fault']
    allowed = [f for f in faults if any(re.search(p, f['what'] + ': ' + f['text']) for p in sc.get('faults_expected', []))]
    bad = [f for f in faults if f not in allowed and f['what'] != 'simulator']       # that one has its own check
    hits = [e for e in events if e['kind'] == 'axis' and e.get('state') == 'against the frame']
    checks = r['checks']
    for p in sc.get('faults_expected', []):
        hit = [f for f in allowed if re.search(p, f['what'] + ': ' + f['text'])]
        checks.append({'check': 'the simulator reports the fault /%s/' % p, 'ok': bool(hit), 'detail': '%.1f s %s: %s' % (hit[0]['t'], hit[0]['what'], hit[0]['text']) if hit else 'it did not'})
    if bad:
        checks.append({'check': 'no faults in the machine', 'ok': False, 'detail': '; '.join('%.1f s %s: %s' % (f['t'], f['what'], f['text']) for f in bad[:5])})
    heat = {n: {'max': h['max'], 'last': h['temp']} for n, h in w.get('heaters', {}).items()}
    r['notes'] = conf['notes'] + r.get('notes', []); cfg = conf['sections']
    for tmc in sorted({t.group(1) for o in cfg.values() for t in [re.match(r'\W*(tmc\w+):virtual_endstop', o.get('endstop_pin', ''))] if t}):
        o = cfg.get(tmc.replace('_', ' ', 1), {}); v = [o[k] for k in ('driver_sgthrs', 'driver_sgt', 'driver_sg4_thrs') if k in o]
        r['notes'].append('%s homes without a switch (sensitivity %s): the simulated motor trips when the axis meets the frame, whatever that number is. The real printer may trip too early or not at all; test it there' % (tmc.split('_', 1)[1], v[0] if v else 'not set'))
    refused = sorted(set(re.findall(r'^simtime: refused to open (.*)$', (out / 'klippy.out').read_text(errors='replace') if (out / 'klippy.out').exists() else '', re.M)))
    r['notes'] += ['klippy wanted to open the device %s: refused, it is not part of the simulation' % x for x in refused]
    ok = bool(checks) and all(c['ok'] for c in checks); t_end = w.get('t') or max((e['t'] for e in events), default=None)
    s = {'machine': m['_name'], 'title': m['title'], 'firmware': 'klipper', 'level': m['level'], 'level_why': m['level_why'], 'scenario': sc['_name'], 'good_firmware': sc['good'], 'ok': ok,
         'axes': {n: a['pos'] for n, a in w.get('axes', {}).items()}, 'lost_mm': {n: a['lost_mm'] for n, a in w.get('axes', {}).items()}, 'max_speed': {n: a['max_speed'] for n, a in w.get('axes', {}).items()},
         'heaters': heat, 'heaters_off': all(h['on'] == 0 for h in w['heaters'].values()) if 'heaters' in w else None, 'motors_off': not any(x['on'] for x in w['motors'].values()) if 'motors' in w else None,      # None = not known
         'lines_read': r.get('lines_read'), 'lines_total': r.get('lines_total'), 'faults': faults, 'against_frame': len(hits), 'checks': checks,
         'klippy_state': r.get('state'), 'klippy_message': r.get('state_message'), 'config_changes': conf['changes'], 'boards': w.get('boards', {}),
         'no_network': conf['no_network'], 'own_devices': conf['own_devices'], 'virtual_seconds': t_end, 'wall_seconds': round(wall, 1), 'notes': r.get('notes', [])}
    (out / 'summary.json').write_text(json.dumps(s, indent=1) + '\n')
    with open(out / 'events.jsonl', 'a') as f:
        f.write(json.dumps({'t': t_end or 0, 'kind': 'end', 'ok': ok}) + '\n')
    shutil.rmtree(out / 'dev', ignore_errors=True)      # links to terminals that are gone; here such a name could be somebody else's
    for junk in ('host-temp', 'clock.shm', 'control.sock', 'klippy.sock', 'klippy.tty'):
        (out / junk).unlink(missing_ok=True)
    return 0 if ok else 1
