# 8-bit boards

```
./fetch.sh                          # makers' .hex files into firmware/
build/build-sim.sh /tmp/simavr-work # sim/bin/avrsim (needs git, curl, gcc, make, libelf headers; 300 MB in the work folder)
build/build-marlin.sh /tmp/marlin-work [ender-3 m2 ...]   # official Marlin with official example settings (1.2 GB)
sim/sim list
sim/sim run printrbot-play --scenario print --out out/play
sim/sim run ender-3 --gcode my.gcode --out out/mine
sim/sim run ender-3 --firmware my-build.hex --out out/mine
sim/sim run prusa-mk2s --scenario print --out out/mk2s   # from the card, as this printer does
python3 sim/screen.py out/play/events.jsonl screen.png   # what the screen showed, on machines that have one
```

Exit code: 0 every check good, 1 a check failed, 2 the run could not be made. `--config` takes a folder with `eeprom.hex` in it.

**A new machine:** copy a file in `machines/`: pins, steps per mm, travel, switches, heaters, and what is assumed. `--scenario pins` finds out which pin does what on an unknown board.
A firmware that says `start` and then answers nothing may be waiting for its first-run wizard or calibration: give it the settings those leave behind, as `[eeprom]` in the machine file (addresses from its eeprom.h; see `prusa-mk2s.toml`). A motor it never switches off goes under `[stays_on]`, with the source line.
Scenarios in `scenarios/` say what a good firmware does. `sim/physics.toml` has each heater and sensor number with its origin.

Not simulated: motor strength and missed steps, bed shape, filament flow, noise, boot loader.
The MakerBot machines of the original set are left out here: their firmware files are not fetched by a script.
