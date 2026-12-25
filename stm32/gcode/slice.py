#!/usr/bin/env python3
"""Slice the small test part with PrusaSlicer's own vendor profiles.
usage: slice.py VENDOR.ini PRINTER PRINT FILAMENT OUT.gcode [key=value ...]
PrusaSlicer's command line wants a flat config, so the 'inherits' chain of the vendor bundle is resolved here.
The flatpak's program is run read-only in bwrap; nothing is written outside a temporary home."""
import os, subprocess, sys, tempfile
APP = "/var/lib/flatpak/app/com.prusa3d.PrusaSlicer/current/active/files"
RT = "/var/lib/flatpak/runtime/org.gnome.Platform/x86_64/50/active/files"

def bundle(path):
    c, sec = {}, None
    for l in open(path, encoding="utf-8"):
        l = l.rstrip("\n")
        if not l.strip() or l.lstrip()[0] in ";#": continue
        if l[0] == "[": sec = c.setdefault(l.strip()[1:-1], {})
        elif "=" in l:
            k, v = l.split("=", 1); sec[k.strip()] = v.strip()
    return c

def flat(c, kind, name, seen=()):
    sec = f"{kind}:{name}"
    if sec not in c: raise SystemExit(f"no preset [{sec}]")
    out = {}
    for parent in [p.strip() for p in c[sec].get("inherits", "").split(";") if p.strip()]:
        out.update(flat(c, kind, parent))
    out.update({k: v for k, v in c[sec].items() if k != "inherits"})
    return out

def cube(path, x=12, y=12, z=0.6):
    v = [(a*x, b*y, d*z) for d in (0, 1) for b in (0, 1) for a in (0, 1)]
    q = [(0,2,3,1),(4,5,7,6),(0,1,5,4),(2,6,7,3),(0,4,6,2),(1,3,7,5)]
    with open(path, "w") as f:
        f.write("solid c\n")
        for a, b, c_, d in q:
            for t in ((a, b, c_), (a, c_, d)):
                f.write(" facet normal 0 0 0\n  outer loop\n" + "".join("   vertex %g %g %g\n" % v[i] for i in t) + "  endloop\n endfacet\n")
        f.write("endsolid c\n")

def main():
    ini, printer, prnt, fil, out, *over = sys.argv[1:]
    c = bundle(ini if os.path.exists(ini) else f"{APP}/share/PrusaSlicer/profiles/{ini}")
    cfg = {}
    for kind, n in (("print", prnt), ("filament", fil), ("printer", printer)): cfg.update(flat(c, kind, n))
    for k in ("compatible_printers", "compatible_printers_condition", "compatible_prints", "compatible_prints_condition", "renamed_from", "alias"): cfg.pop(k, None)
    cfg.update(dict(o.split("=", 1) for o in over))
    cfg["printer_settings_id"], cfg["print_settings_id"], cfg["filament_settings_id"] = printer, prnt, fil
    with tempfile.TemporaryDirectory(dir=os.path.dirname(os.path.abspath(out))) as t:
        open(f"{t}/c.ini", "w").write("".join(f"{k} = {v}\n" for k, v in cfg.items()))
        cube(f"{t}/part.stl")
        cmd = ["bwrap", "--ro-bind", RT, "/usr", "--ro-bind", APP, "/app", "--symlink", "usr/lib", "/lib", "--symlink", "usr/lib64", "/lib64",
               "--symlink", "usr/bin", "/bin", "--ro-bind", "/etc", "/etc", "--proc", "/proc", "--dev", "/dev", "--tmpfs", "/tmp", "--bind", t, "/w",
               "--unshare-all", "--setenv", "HOME", "/w", "--setenv", "LD_LIBRARY_PATH", "/app/lib", "--chdir", "/w",
               "/app/bin/prusa-slicer", "--export-gcode", "--load", "c.ini", "--datadir", "/w/d", "-o", "/w/o.gcode", "part.stl"]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode or not os.path.exists(f"{t}/o.gcode"): raise SystemExit(r.stdout[-2000:] + r.stderr[-3000:])
        g = open(f"{t}/o.gcode").read()
    open(out, "w").write(g); print(out, len(g.splitlines()), "lines")
main()
