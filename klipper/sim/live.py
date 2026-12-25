"""sim live MACHINE: the simulated printer in real time with Moonraker and Mainsail on top.

Everything (simulator, klippy, Moonraker) runs in a network namespace that has nothing but its own
loopback, so none of it can reach a network. This process is the only door: it listens on 127.0.0.1,
hands Mainsail's pages out and passes Moonraker's own paths on through a socket file.
"""
import asyncio, mimetypes, os, re, shutil, signal, socket, subprocess, sys, tempfile, time
from pathlib import Path
if sys.argv[1:2] != ['--inner']:
    from engines import klipper
    R = klipper.RUNTIME

API = re.compile(r'/(websocket|klippysocket|printer|server|access|machine|api|debug)(/|\?|$)')
CONF = """[server]
host: 127.0.0.1
port: 7125
klippy_uds_address: {klippy}
[authorization]
trusted_clients:
    127.0.0.1
cors_domains:
    http://127.0.0.1:*
    http://localhost:*
[machine]
provider: none
validate_service: False
validate_config: False
"""


NOT_YET = b'HTTP/1.1 502 Moonraker is not up yet\r\nContent-Length: 0\r\nConnection: close\r\n\r\n'


async def pipe(r, w):
    try:
        while d := await r.read(65536):
            w.write(d); await w.drain()
    except (ConnectionError, OSError):
        pass
    finally:
        w.close()


async def inner(sock):
    'inside the namespace: socket file -> Moonraker'
    async def one(r, w):
        try:
            r2, w2 = await asyncio.open_connection('127.0.0.1', 7125)
        except OSError:
            w.write(NOT_YET); w.close(); return
        await asyncio.gather(pipe(r, w2), pipe(r2, w))
    async with await asyncio.start_unix_server(one, sock) as s:
        await s.serve_forever()


async def outer(port, sock, web, done):
    async def one(r, w):
        try:
            head = await r.readuntil(b'\r\n\r\n')
        except (asyncio.IncompleteReadError, asyncio.LimitOverrunError, ConnectionError):
            w.close(); return
        path = (head.split(b' ', 2) + [b'', b''])[1].decode('latin1')
        if API.match(path):
            if b'upgrade:' not in head.lower():
                head = re.sub(rb'(?im)^connection:.*\r\n', b'', head)[:-2] + b'Connection: close\r\n\r\n'
            try:
                r2, w2 = await asyncio.open_unix_connection(sock)
            except OSError:
                w.write(NOT_YET); w.close(); return
            w2.write(head); await asyncio.gather(pipe(r, w2), pipe(r2, w)); return
        f = (web / path.split('?')[0].lstrip('/')).resolve()
        if not f.is_relative_to(web) or not f.is_file():
            f = web / 'index.html'
        d = f.read_bytes(); t = mimetypes.guess_type(f.name)[0] or 'application/octet-stream'
        w.write(b'HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %d\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n' % (t.encode(), len(d)) + d)
        try:
            await w.drain()
        except ConnectionError:
            pass
        w.close()
    async with await asyncio.start_server(one, '127.0.0.1', port):
        await done()


def main(a):
    for need in ('venv-moonraker/bin/python', 'moonraker/moonraker/server.py', 'mainsail/index.html'):
        if not (R / need).exists():
            raise SystemExit('%s is missing: run ./setup.sh first' % (R / need))
    with tempfile.TemporaryDirectory() as t:
        alone = klipper.alone(Path(t))
    if not alone[2]:
        raise SystemExit('this computer does not allow private namespaces (unshare -rnum); without them Moonraker could reach the network')
    with socket.socket() as t:
        t.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            t.bind(('127.0.0.1', a.port))
        except OSError as e:
            raise SystemExit('port %d: %s; choose another with --port' % (a.port, e.strerror))
    m, out, world, drv, conf = klipper.run(a.machine, a.firmware, a.config, out=a.out, speed=a.speed, live=True, scenario={'_name': 'live', 'good': '', 'step': []})
    data = out / 'home/printer_data'; gdir = conf['gcodes']
    (data / 'logs').mkdir(exist_ok=True)
    if gdir.resolve() != (data / 'gcodes').resolve() and not a.no_link:      # Moonraker stores files in printer_data/gcodes, this config reads another folder
        (data / 'gcodes').symlink_to(gdir); print('[virtual_sdcard] %s: linked to the folder Moonraker uses (see FINDINGS.md)' % conf['sections']['virtual_sdcard']['path'])
    for n in conf['notes']:
        print('note: ' + n)
    (out / 'config/moonraker.conf').write_text(CONF.format(klippy='/srv/klippy.sock'))
    sock = 'moonraker-http.sock'; web = (R / 'mainsail').resolve(); os.chdir(out)      # socket paths may have 107 characters at most: keep them relative
    env = {'PATH': '/usr/bin:/bin:/usr/sbin:/sbin', 'HOME': str(out / 'home'), 'LANG': 'C.UTF-8', 'PYTHONPATH': str(R / 'moonraker')}
    log = open(out / 'moonraker.out', 'wb'); here = Path(__file__).resolve()
    # One namespace for Moonraker and its door; it is "root" only inside. /srv is the run's folder there: a socket's path may have
    # 107 characters at most and Moonraker wants it absolute. Nothing of this shows outside.
    sh = 'hostname simulator; ip link set lo up; mount --bind "$8" /srv || exit 1\n' + klipper.OWN_DEV + '"$1" "$2" --inner "$3" & exec "$4" -m moonraker -d "$5" -c "$6"'
    mr = subprocess.Popen(['unshare', '-rnum', 'sh', '-c', sh, 'sh', str(out / '.dev-moonraker'), sys.executable, str(here), sock, str(R / 'venv-moonraker/bin/python'), str(data), str(out / 'config/moonraker.conf'), str(out)],
                          cwd=out, env=env, stdout=log, stderr=log, start_new_session=True)
    print('%s, level %s, real time x%g\nMainsail:  http://127.0.0.1:%d\nMoonraker: http://127.0.0.1:%d/server/info\nfiles in   %s\nA fault while it runs: echo "sensor extruder open" > %s/inject   (see README.md)\nCtrl-C ends it.' % (m['title'], m['level'], a.speed, a.port, a.port, out, out), flush=True)
    stop = []
    for s in (signal.SIGTERM, signal.SIGINT):
        signal.signal(s, lambda *_: stop.append(1))

    async def done():
        while not stop and drv.poll() is None and world.poll() is None and mr.poll() is None:
            await asyncio.sleep(.2)
    try:
        asyncio.run(outer(a.port, sock, web, done))
    finally:
        ended = 'klippy or the simulator ended, see klippy.log, driver.log and world.log' if drv.poll() is not None or world.poll() is not None else 'Moonraker ended, see moonraker.out'
        for p in (mr,):
            try:
                os.killpg(p.pid, signal.SIGTERM); time.sleep(1); os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        (out / 'stop').write_text('')
        cut = klipper.finish(world, drv, 15, 10)
        why = 'stopped' if stop else 'ended by itself: ' + (klipper.world_fault(out) or cut or ended)
        for junk in ('host-temp', 'clock.shm', 'control.sock', 'klippy.sock', 'klippy.tty', 'moonraker-http.sock'):
            (out / junk).unlink(missing_ok=True)
        shutil.rmtree(out / 'dev', ignore_errors=True)
        print(why, flush=True)
    return 0 if stop else 1


if __name__ == '__main__' and sys.argv[1:2] == ['--inner']:
    asyncio.run(inner(sys.argv[2]))
