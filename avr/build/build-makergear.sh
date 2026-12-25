#!/bin/bash
# build-makergear.sh WORKDIR : MakerGear's own M2 firmware from its published source, settings unchanged. MakerGear publishes no .hex.
set -e; here=$(cd "$(dirname "$0")/.." && pwd); W=${1:?give a work folder}; mkdir -p "$W"; W=$(cd "$W" && pwd); cd "$W"
export HOME="$W/home" PLATFORMIO_CORE_DIR="$W/pio" PIP_CACHE_DIR="$W/pipcache" PLATFORMIO_SETTING_ENABLE_TELEMETRY=no; mkdir -p "$HOME" m2
[ -x venv/bin/pio ] || { python3 -m venv venv; venv/bin/pip -q install platformio==6.2.0; }
C=77649b09c7250ca60c53d5869f226bb50e5fa09f
[ -d m2/m2firmware/Marlin ] || { git init -q m2/m2firmware; git -C m2/m2firmware fetch -q --depth 1 https://github.com/MakerGear/m2firmware $C; git -C m2/m2firmware checkout -q FETCH_HEAD; }
# one name in the 2015 source (fpos_t) is taken by today's compiler: renamed, nothing else is touched
sed -i 's/\bfpos_t\b/sdfpos_t/g' m2/m2firmware/Marlin/Sd*.cpp m2/m2firmware/Marlin/Sd*.h m2/m2firmware/Marlin/cardreader.*
cat > m2/platformio.ini <<'I'
[platformio]
src_dir = m2firmware/Marlin
[env:m2]
platform = atmelavr@4.2.0
board = megaatmega2560
framework = arduino
lib_deps = olikraus/U8glib@1.19.1
build_flags = -fpermissive -w
I
"$W/venv/bin/pio" run -s -j4 -d m2 > build-makergear.log 2>&1 || { tail -30 build-makergear.log; exit 1; }
cp m2/.pio/build/m2/firmware.hex "$here/firmware/makergear-m2-own.hex"; ls -la "$here/firmware/makergear-m2-own.hex"
