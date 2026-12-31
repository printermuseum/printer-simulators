# Printer simulators

Real 3D printer firmware on simulated boards. The firmware file that would be flashed runs on a simulated processor, with simulated motors, end switches, heaters, sensors and fans around it. A run records what the machine did. Nothing here talks to a real printer.

The recordings can be shown on a printer's CAD model in the viewer of the collection repository (its `make/` folder says how).

| Folder | Firmware | Machines |
|---|---|---|
| [`avr/`](avr) | Marlin and makers' stock firmware, 8-bit boards | Printrbot Play and Simple Metal, Creality Ender 3 and 5, CR-10, CR-10S, CR-10 V2, MakerGear M2, RAMPS i3, Ultimaker Original+, Original Prusa i3 MK2S, Replicator 2 (Marlin example settings) |
| [`klipper/`](klipper) | Klipper | Printrbot Play with an SKR Mini E3 V2, Voron 2.4 (LDO kit) |
| [`stm32/`](stm32) | Prusa MINI, 32-bit Creality and BTT Marlin | see `stm32/README.md` |

No firmware is in this repository. Each folder fetches it from its own makers, or builds it from their source.

## From clone to a recorded run

You need 64-bit Linux, gcc, make, git, curl, Python 3.11 or newer with venv and pip, the Python headers, xz, and the libelf headers
(Debian and Ubuntu: `sudo apt install build-essential git curl python3-venv python3-dev libelf-dev xz-utils bzip2`; Fedora: `sudo dnf install gcc make git curl python3 python3-devel elfutils-libelf-devel xz bzip2`).

**8-bit Marlin, Printrbot Play, the maker's own file** (a few minutes):

```
cd avr
./fetch.sh                          # the makers' .hex files
build/build-sim.sh /tmp/simavr-work # builds sim/bin/avrsim once
sim/sim run printrbot-play --scenario print --out out/play
```

**Klipper, Voron 2.4** (about 5 minutes the first time, most of it the ARM compiler and six firmware builds):

```
cd klipper
./setup.sh                          # fetches Klipper, Moonraker, Mainsail; builds the firmware and the simulator
sim/sim run voron24 --scenario print --out out/voron
```

A run leaves `events.jsonl` (what happened, one event a line) and `summary.json` (every check) in the `--out` folder. Exit code 0 means every check passed.
A check that fails can be the firmware's fault, the config's or the simulator's: read the line.

## What a good run does not prove
Physics is estimated: heater power, mass and switch positions are marked "assumed" in each machine file. Nothing was compared with a log from a real machine.

## Licence and credit
GPL-3.0, see [LICENSE](LICENSE). [SOURCES.md](SOURCES.md) lists what is fetched, from where and under which licence.
