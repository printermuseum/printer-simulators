"""Makes the copy of a config that a run uses. Only what must change does: the port names, always; everything
else is listed in `changes`. Your own files are only read."""
import json, os, re, shutil, subprocess
from pathlib import Path

LIMIT = 300 << 20       # bytes; more than that is not a config folder
OURS = ('sim-completion.cfg', 'sim-live.cfg')


def copy_tree(src, dst, skip, notes):
    'the whole folder, links followed (each folder once). What cannot be copied is named.'
    seen = set(); total = 0
    for d, dirs, files in os.walk(src, followlinks=True):
        real = os.path.realpath(d)
        if real in seen or Path(real).is_relative_to(skip):
            dirs[:] = []; continue
        seen.add(real); to = dst / os.path.relpath(d, src); to.mkdir(exist_ok=True)
        dirs[:] = sorted(x for x in dirs if x != '.git')
        for f in files:
            p = Path(d, f)
            if not p.is_file():         # a socket, a device, a link to nothing
                notes.append('not copied from the config folder: %s (not a file)' % p.relative_to(src)); continue
            total += p.stat().st_size
            if total > LIMIT:
                raise SystemExit('%s holds more than %d MB: give the folder with the config files only' % (src, LIMIT >> 20))
            shutil.copyfile(p, to / f)


def options(lines):
    '''(first line, line after the last, section, option) of every option, read the way Klipper does: "#" ends a line,
    names in any case, a value may go on in deeper indented lines'''
    out = []; sec = None; cur = None; indent = 0
    for i, l in enumerate(lines):
        l = l.split('#', 1)[0]; l = re.sub(r'(^|\s);.*', '', l)
        if not l.strip():
            continue
        depth = len(l) - len(l.lstrip())
        if cur is not None and depth > indent:
            out[cur][1] = i + 1; continue
        indent = depth; cur = None
        h = re.match(r'\[(.+)\]', l.strip())
        if h:
            sec = h.group(1); continue
        o = re.match(r'(.*?)\s*[:=]', l.strip())
        if o and sec is not None:
            out.append([i, i + 1, sec, o.group(1).lower()]); cur = len(out) - 1
    return out


def set_option(text, wanted, value):
    'replaces the value of every option for which wanted(section, option) holds; line numbers stay. Returns text, [(line, section)]'
    lines = text.split('\n'); hit = []
    for a, b, sec, opt in options(lines):
        if wanted(sec, opt):
            v = value(sec); pad = re.match(r'\s*', lines[a]).group(0)
            lines[a:b] = [pad + opt + ': ' + v] + [''] * (b - a - 1); hit.append((a + 1, sec))
    return '\n'.join(lines), hit


def is_board(section):
    return section.split()[:1] == ['mcu']


class Copy:
    def __init__(self, dst, runtime):
        self.dst, self.runtime = dst, runtime

    def read(self):
        p = subprocess.run([str(self.runtime / 'venv/bin/python'), '-I', '-B', str(Path(__file__).with_name('read_config.py')), str(self.runtime / 'klipper/klippy'), str(self.dst)], capture_output=True, text=True)
        if p.returncode:
            raise SystemExit('the config cannot be read: ' + p.stderr[-500:])
        self.info = json.loads(p.stdout.rstrip().split('\n')[-1]); return self.info

    def text(self, f, new=None):
        if new is None:
            return (self.dst / f).read_text('utf-8', 'surrogateescape')
        (self.dst / f).write_text(new, 'utf-8', 'surrogateescape')

    def set(self, wanted, value):
        'in every file Klipper reads'
        done = []
        for f in self.info['files']:
            if (self.dst / f).is_file():
                t, hit = set_option(self.text(f), wanted, value)
                if hit:
                    self.text(f, t); done += [(f, line, sec) for line, sec in hit]
        return done


def prepare(m, config, out, root, runtime, as_given, live, own=''):
    'returns dict(changes, notes, sections, gcodes = the folder print files go to)'
    src = (Path(config) if config else root / m['config']).resolve(); dst = out / 'config'; changes, notes = [], []
    if not (src / 'printer.cfg').exists():
        raise SystemExit('no printer.cfg in %s' % (config or m['config']))
    dst.mkdir(); copy_tree(src, dst, out, notes); c = Copy(dst, runtime)
    for f in OURS:
        if (dst / f).exists():
            raise SystemExit('the config folder has a file %s: the simulator needs that name' % f)
    for inc in [] if as_given else m.get('includes', []):
        if not (dst / inc).exists() and re.search(r'^\[include\s+%s\s*\]' % re.escape(inc), c.text('printer.cfg'), re.M):
            shutil.copyfile(root / 'boards' / inc, dst / inc); changes.append('added the board file %s the config asks for (boards/%s)' % (inc, inc))
    client = '' if as_given else m.get('client', ''); had = c.read()['sections']
    if client and 'virtual_sdcard' in had:      # the config already says how files are printed: nothing of ours on top
        client = ''
    if client:
        name = os.path.basename(client)
        if not (dst / name).exists():
            shutil.copyfile(root / 'completions' / client, dst / name); changes.append('added %s, the file Mainsail brings along (completions/%s, unmodified)' % (name, client))
        client = '[include %s]\n' % name
    text = c.text('printer.cfg')
    if (m.get('completion') or client or own) and not as_given:
        extra = client + ((root / 'completions' / m['completion']).read_text() if m.get('completion') else '') + own; (dst / OURS[0]).write_text(extra)
        changes += ['completion: ' + l for l in extra.split('\n') if l.strip() and not l.startswith('#')]
        # an [include] on the last line before Klipper's own SAVE_CONFIG block, so it wins over what is above it
        mark = text.find('#*# <---------------------- SAVE_CONFIG'); add = '\n[include %s]\n' % OURS[0]
        c.text('printer.cfg', text + add if mark < 0 else text[:mark] + add.lstrip('\n') + '\n' + text[mark:])
    info = c.read()
    if info['outside']:
        raise SystemExit('this leads out of the config folder, where nothing is copied or checked: %s. Put the file into the folder and include it from there' % '; '.join(info['outside']))
    for old, new in [] if as_given else m.get('edits', []):
        n = {f: c.text(f).count(old) for f in info['files']}; at = [f for f in n if n[f]]
        if not at and config:
            continue                    # a config of the user's own that has this put right already
        if sum(n.values()) != 1:
            raise SystemExit('edit for %r fits %d times' % (old, sum(n.values())))
        c.text(at[0], c.text(at[0]).replace(old, new)); changes.append('changed %r to %r' % (old, new) + ('' if at[0] == 'printer.cfg' else ' in ' + at[0]))
    links = {x['name']: 'dev/' + x['name'] for x in m.get('mcu', []) + m.get('linux_mcu', [])}

    def link(sec):
        n = sec.split(None, 1)[1] if ' ' in sec else 'main'
        if n not in links:
            raise SystemExit('the config has a board "%s" the machine file does not have' % n)
        return links[n]
    for f, line, sec in c.set(lambda s, o: is_board(s) and o == 'serial', link):
        changes.append('%s line %d: serial port of [%s] -> %s' % (f, line, sec, link(sec)))
    sections = c.read()['sections']

    def move(section, option, folder, keep):
        'a path of the real machine: the run stays inside its own folder. ~ is out/home there'
        v = sections.get(section, {}).get(option)
        if v is None:
            return None
        p = (out / 'home' / v[2:]) if v.startswith('~/') else out / v
        if v.startswith('~') and not v.startswith('~/') or not Path(os.path.normpath(p)).is_relative_to(out):
            new = folder + ('/' + os.path.basename(v) if keep else ''); c.set(lambda s, o: s == section and o == option, lambda s: new)
            changes.append('[%s] %s -> %s' % (section, option, new)); p = out / 'home' / new[2:]
        return Path(os.path.normpath(p))
    gdir = move('virtual_sdcard', 'path', '~/printer_data/gcodes', False) or out / 'home/printer_data/gcodes'; gdir.mkdir(parents=True, exist_ok=True)
    move('save_variables', 'filename', '~/printer_data/config', True)
    pd = out / 'home/printer_data'; pd.mkdir(parents=True, exist_ok=True); (pd / 'config').symlink_to('../../config')      # ~/printer_data/config is this copy
    if live:
        (dst / OURS[1]).write_text(''.join('[%s]\n' % s for s in ('pause_resume', 'display_status') if s not in sections) or '# nothing to add\n')
        c.text('printer.cfg', '[include %s]\n' % OURS[1] + c.text('printer.cfg'))
    # The last word: what Klipper's own parser finds in the finished copy. With an error in it klippy stops before it opens a port.
    info = c.read(); sections = info['sections']
    for s, o in sections.items():
        if is_board(s):
            if 'canbus_uuid' in o:
                raise SystemExit('[%s] is reached over CAN (canbus_uuid): the simulated boards hang on USB, so give it a "serial:" line instead' % s)
            if 'serial' in o and o['serial'] != link(s):
                raise SystemExit('the serial port of [%s] could not be replaced (%r): not started, so that no real port is opened' % (s, o['serial']))
        elif 'serial' in o:
            notes.append('[%s] wants the port %s: that device is not simulated and does not exist in the run' % (s, o['serial']))
    notes += ['%s matches no file; Klipper does not mention that' % e for e in info['empty']]
    return {'changes': changes, 'notes': notes, 'sections': sections, 'gcodes': gdir}
