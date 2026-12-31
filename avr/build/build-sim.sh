#!/bin/bash
# build-sim.sh WORKDIR : fetches simavr and the AVR headers, adds the AT90USB1286, mends the timer interrupts, builds sim/bin/avrsim.
# Needs git, curl, gcc, make, libelf headers. Uses about 300 MB in WORKDIR, which may be deleted afterwards.
set -e; here=$(cd "$(dirname "$0")/.." && pwd); W=${1:?give an empty work folder}; mkdir -p "$W"; W=$(cd "$W" && pwd); cd "$W"
SIMAVR=56ceb63de7a9529f24eddd3f5114c6a38fb3a1ae
TC=avr-gcc-7.3.0-atmel3.6.1-arduino7-x86_64-pc-linux-gnu.tar.bz2
SUM=bd8c37f6952a2130ac9ee32c53f6a660feb79bee8353c8e289eb60fdcefed91e
[ -d simavr ] || { git init -q simavr; git -C simavr fetch -q --depth 1 https://github.com/buserror/simavr $SIMAVR; git -C simavr checkout -q FETCH_HEAD; }
[ -d tc/avr ] || { mkdir -p tc; curl -sSfL -o tc/$TC https://downloads.arduino.cc/tools/$TC; echo "$SUM  tc/$TC" | sha256sum -c -; python3 -c 'import sys, tarfile; tarfile.open(sys.argv[1]).extractall("tc", filter="tar")' tc/$TC; rm tc/$TC; }
cp "$here/sim/avr/sim_usb1286.c" simavr/simavr/cores/
# simavr loses a timer interrupt whose flag goes up while the firmware has it switched off for a moment; a real chip runs it as soon as it is on again
git -C simavr checkout -q simavr/sim/avr_timer.c; git -C simavr apply "$here/sim/avr/simavr-timer-enable.patch"
cd simavr/simavr
# the list of processors (sim_core_config.h, sim_core_decl.h) is made by simavr's own makefile
make AVR_ROOT="$W/tc/avr/avr" CC=gcc config >/dev/null
CORES="$(ls cores/sim_mega{2560,1280,1284,644}.c cores/sim_megax4.c cores/sim_usb1286.c)"
for f in sim_core_config.h sim_core_decl.h; do cp $f $f.all; done
sed -i -E '/CONFIG_(MEGA2560|MEGA1280|MEGA1284|MEGA644|MEGAX4|USB1286) /!{/^#define CONFIG_(MEGA|TINY|USB)/d}' sim_core_config.h
mkdir -p "$here/sim/bin"
O="-O3 -march=x86-64-v2 -flto=4 -fno-strict-aliasing -w -ffile-prefix-map=$W=. -ffile-prefix-map=$here=."
rm -rf o; mkdir o; objs=""
for c in $CORES; do gcc $O -DAVR_CORE=1 -std=gnu11 -Isim -I. -Icores -I"$W/tc/avr/avr/include" -c $c -o o/$(basename $c .c).o; done
gcc $O -std=gnu11 -Isim -I. -Icores -I"$here/sim/avr" "$here/sim/avr/avrsim.c" $(ls sim/sim_*.c sim/avr_*.c) o/*.o -lelf -lm -s -o "$here/sim/bin/avrsim"
cp sim_core_config.h.all sim_core_config.h
ls -la "$here/sim/bin/avrsim"
