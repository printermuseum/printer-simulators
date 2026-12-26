# Klipper printers

```
./setup.sh                 # everything, firmware built from Klipper's source (about 1.5 GB while it builds)
sim/sim list
sim/sim run voron24 --scenario home --out out/home
sim/sim run printrbot-play --scenario print --out out/print
sim/sim run voron24 --scenario print --gcode my.gcode --out out/mine
sim/sim run voron24 --config DIR --as-given --scenario print --out out/yours   # your own printer.cfg folder, never written to
sim/sim live voron24 --out out/live                                            # Mainsail on http://127.0.0.1:7125
```

Needs Linux, gcc, git, curl, make, xz, Python 3.11 or newer with venv and headers (python3-dev). The run is put in a network namespace without a network where the system allows user namespaces; `live` needs them.
No serial port of your computer is opened: the board's ports are replaced by simulated ones.

`configs/printrbot-play-example/` is an example written from Printrbot's published settings. It is not for flashing to a machine as it is.

**A new machine:** copy a file in `machines/`: boards, pins, travel, switches, heaters. Chips so far: STM32F103, STM32F446, RP2040, SAM4E8E.

The simulated processors are in `sim/world/`; a register nobody modelled ends the run with its address. Processor time is approximate, physics is estimated, and nothing was compared with a real machine.
