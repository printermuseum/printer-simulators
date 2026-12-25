#!/usr/bin/env python3
"""Which touches of the frame count as "driven against the frame". Made-up events, no emulator: the MINI homes by touching, the others never may."""
import os, sys, tempfile
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim"))
import core
bad = 0
def case(name, want, touch, events, file="G28\nG1 X10\n", card=False):
    global bad; d = tempfile.mkdtemp(); g = d + "/f.gcode"; open(g, "w").write(file)
    b = core.Backend({"home_touch": touch} if touch else {}, "", None, d); r = core.Runner(b, {}, g, d); r.card_t = 0.0 if card else None
    for t, what, *x in events:
        r.t = t
        if what == "g28": r.homing = x[0]
        elif what == "place": r.reports.append(t)
        else: r.observe({"axes": {}, "hits": [{"axis": what, "end": x[0], "mm": 0.0}]})
    r.f.close(); n = len(r.bad_hits()); ok = n == want; bad += not ok; print("  ok " if ok else "  BAD", f"{name}: {n} counted, wanted {want}")
M = {"X": "max", "Y": "min"}
case("MINI, line by line: touches during G28", 0, M, [(5, "g28", True), (9, "X", "max"), (10, "Y", "min"), (15, "g28", False)])
case("MINI: the same end after G28", 1, M, [(5, "g28", True), (9, "X", "max"), (15, "g28", False), (20, "X", "max")])
case("MINI: the wrong end during G28", 1, M, [(5, "g28", True), (9, "X", "min"), (15, "g28", False)])
case("MINI: Z during G28", 1, M, [(5, "g28", True), (9, "Z", "min"), (15, "g28", False)])
case("printer with switches: a hit during G28", 1, None, [(5, "g28", True), (9, "X", "max"), (15, "g28", False)])
case("MINI, from the stick: touches before the place is told", 0, M, [(9, "X", "max"), (10, "Y", "min"), (15, "place")], card=True)
case("MINI, from the stick: a hit after it", 1, M, [(9, "X", "max"), (15, "place"), (30, "X", "max")], card=True)
case("MINI, from the stick: G28 twice in the file", 1, M, [(9, "X", "max"), (15, "place"), (20, "X", "max"), (25, "place"), (30, "Y", "min")], "G28\nG28\n", True)
case("MINI, from the stick: a file without G28", 1, M, [(9, "X", "max"), (15, "place")], "G1 X400\nM114\n", True)
case("printer with switches, from the card", 1, None, [(9, "X", "max"), (15, "place")], card=True)
sys.exit(bad > 0)
