#!/bin/bash
# Fetches and builds what the simulator needs. No root, nothing outside this folder.
#   ./setup.sh            runtime/ (simulator, klippy, Moonraker, Mainsail) and firmware/klipper/
#   ./setup.sh runtime    only runtime/, keeps the firmware files that are here (no compiler for ARM needed)
#   ./setup.sh world      only the simulator itself (after a change in sim/world)
# Needs: gcc, make, git, curl, python3 (3.11 or newer) with venv, pip and headers (python3-dev), xz, bzip2, binutils. About 1.5 GB while it builds the
# firmware; build/ is removed at the end (KEEP=1 keeps it).
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"; ROOT=$PWD; B=$ROOT/build; what=${1:-all}
KLIPPER=f80637c298f8cfe7bf4c3fe57b5dbf7d40266e19                 # 2026-12-22
MOONRAKER=37f11fc3ac60741b4a0a01d73301402a10b91c5e               # 2026-12-24
MAINSAIL=v2.20.0; MAINSAIL_SHA=d221290d60ccc4dc7e9de95588c853d9488f5c4534d688e628c4ee41ee1247db
GCC=14.2.rel1; GCC_SHA=62a63b981fe391a9cbad7ef51b17e49aeaa3e7b0d029b36ca1e9c3b2a9b78823
export TMPDIR=$B/tmp PIP_NO_CACHE_DIR=1 PIP_DISABLE_PIP_VERSION_CHECK=1 PYTHONDONTWRITEBYTECODE=1
say() { echo "== $*"; }
fetch() { # url file sha256
    [ -f "$2" ] || curl -fsSL -o "$2" "$1"; echo "$3  $2" | sha256sum -c --quiet; }
clone() { # url dir commit
    [ -d "$2/.git" ] && return; git init -q "$2"; git -C "$2" fetch -q --depth 1 "$1" "$3"; git -C "$2" checkout -q FETCH_HEAD; }
mkdir -p "$B/tmp" runtime firmware/klipper

say "simulator"
SRC=$(ls sim/world/*.c | grep -v shim.c)
gcc -O2 -Wall -Wextra -Wno-misleading-indentation -Wno-format-truncation $SRC -o runtime/world -lm -lutil
gcc -O2 -Wall -shared -fPIC sim/world/shim.c -o runtime/shim.so
[ "$what" = world ] && { rm -rf "$B"; exit; }

say "Klipper ${KLIPPER:0:7}: klippy"
clone https://github.com/Klipper3d/klipper "$B/klipper" $KLIPPER
rm -rf runtime/klipper; mkdir -p runtime/klipper; cp -r "$B/klipper/klippy" "$B/klipper/COPYING" runtime/klipper/; echo ${KLIPPER:0:7} > runtime/klipper/klippy/.version
[ -x runtime/venv/bin/python ] || python3 -m venv runtime/venv
runtime/venv/bin/pip install -q -r setup/klippy.txt
runtime/venv/bin/python -c "import sys; sys.path.insert(0, 'runtime/klipper/klippy'); import chelper; chelper.get_ffi()"     # builds its C helper once

say "Moonraker ${MOONRAKER:0:7} and Mainsail $MAINSAIL"
clone https://github.com/Arksine/moonraker "$B/moonraker" $MOONRAKER
rm -rf runtime/moonraker runtime/mainsail; mkdir -p runtime/moonraker runtime/mainsail "$B/mainsail"
cp -r "$B/moonraker/moonraker" "$B/moonraker/LICENSE" runtime/moonraker/; echo ${MOONRAKER:0:7} > runtime/moonraker/moonraker/.version
fetch "https://github.com/mainsail-crew/mainsail/releases/download/$MAINSAIL/mainsail.zip" "$B/mainsail/mainsail.zip" $MAINSAIL_SHA
python3 -I -m zipfile -e "$B/mainsail/mainsail.zip" runtime/mainsail
[ -x runtime/venv-moonraker/bin/python ] || python3 -m venv runtime/venv-moonraker
INC=$(python3 -c "import sysconfig; print(sysconfig.get_path('include'))")
if [ ! -f "$INC/Python.h" ]; then       # one package has no ready-made file for new Pythons and needs the headers
    V=$(python3 -c "import platform; print(platform.python_version())"); mkdir -p "$B/python"
    curl -fsSL "https://www.python.org/ftp/python/${V%%[a-z]*}/Python-$V.tar.xz" | tar -xJ -C "$B/python" --strip-components=1 "Python-$V/Include"
    [ -f "$INC/pyconfig.h" ] || [ -f "$INC/pyconfig-64.h" ] || { echo "Python headers are needed: install python3-dev (Debian, Ubuntu) or python3-devel (Fedora)"; exit 1; }
    [ -f "$INC/pyconfig.h" ] && cp "$INC/pyconfig.h" "$B/python/Include/" || cp "$INC/pyconfig-64.h" "$B/python/Include/pyconfig.h"
    export C_INCLUDE_PATH=$B/python/Include:$B/python/Include/internal
fi
runtime/venv-moonraker/bin/pip install -q -r setup/moonraker.txt
unset C_INCLUDE_PATH

if [ "$what" = all ]; then
    say "firmware (Arm GNU toolchain $GCC)"
    fetch "https://developer.arm.com/-/media/Files/downloads/gnu/$GCC/binrel/arm-gnu-toolchain-$GCC-x86_64-arm-none-eabi.tar.xz" "$B/gcc.tar.xz" $GCC_SHA
    [ -d "$B/gcc" ] || { mkdir "$B/gcc"; tar -xJf "$B/gcc.tar.xz" -C "$B/gcc" --strip-components=1; }
    fw() { # name, file that is kept, output file, options...
        local n=$1 to=$2 f=$3; shift 3; echo "   $n"; printf 'CONFIG_%s\n' LOW_LEVEL_OPTIONS=y "$@" > "$B/klipper/.config"
        ( cd "$B/klipper"; rm -rf out; export PATH=$B/gcc/bin:$PATH
          make olddefconfig; make -j4 PYTHON=python3 ) > "$B/$n.log" 2>&1 || { tail -20 "$B/$n.log"; exit 1; }
        for o in "$@"; do grep -qxF "CONFIG_$o" "$B/klipper/.config" || { echo "option $o was not accepted"; exit 1; }; done
        cp "$B/klipper/out/$f" "firmware/klipper/$to"; }
    F103="MACH_STM32=y MACH_STM32F103=y STM32_FLASH_START_7000=y STM32_CLOCK_REF_8M=y STM32_USB_PA11_PA12=y"
    fw skr-mini-e3-v2 stm32f103-skr-mini-e3-v2.bin klipper.bin $F103 'INITIAL_PINS="!PA14"'
    fw no-startup-pin stm32f103-no-startup-pin.bin klipper.bin $F103
    fw leviathan stm32f446.bin klipper.bin MACH_STM32=y MACH_STM32F446=y STM32_FLASH_START_8000=y STM32_CLOCK_REF_12M=y STM32_USB_PA11_PA12=y
    fw rp2040 rp2040.uf2 klipper.uf2 MACH_RPXXXX=y MACH_RP2040=y RPXXXX_USB=y
    fw duet2 sam4e8e.bin klipper.bin MACH_ATSAM=y MACH_SAM4E8E=y ATSAM_USB=y
    fw linux linux.elf klipper.elf MACH_LINUX=y; strip -R .note.gnu.build-id firmware/klipper/linux.elf     # the debug part names folders of this computer, the build ID depends on them
fi
[ -n "${DEV:-}" ] && { python3 -m venv runtime/venv-dev; runtime/venv-dev/bin/pip install -q -r setup/dev.txt; }
[ -n "${KEEP:-}" ] || rm -rf "$B"
say "done: sim/sim run printrbot-play --scenario home --out out/play"
