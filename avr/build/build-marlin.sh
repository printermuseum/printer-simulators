#!/bin/bash
# build-marlin.sh WORKDIR [NAME...] : builds official Marlin 2.1.3 with the official example configs into firmware/marlin-2.1.3-NAME.hex
# The settings files are not changed. Needs python3 and git; PlatformIO, its compiler and libraries stay in WORKDIR (about 1.2 GB; delete it afterwards).
set -e; here=$(cd "$(dirname "$0")/.." && pwd); W=${1:?work folder}; shift; mkdir -p "$W"; W=$(cd "$W" && pwd)
export HOME="$W/home" PLATFORMIO_CORE_DIR="$W/pio" PIP_CACHE_DIR="$W/pipcache" PLATFORMIO_SETTING_ENABLE_TELEMETRY=no; mkdir -p "$HOME"
declare -A C=(  # name = config folder | board environment
 [ender-3]="Creality/Ender-3/CrealityV1|melzi_optimized" [ender-5]="Creality/Ender-5/CrealityV1|melzi_optimized" [cr-10]="Creality/CR-10/CrealityV1|melzi_optiboot_optimized"
 [cr-10s]="Creality/CR-10S/CrealityV1|mega2560" [cr-10-v2]="Creality/CR-10 V2|mega2560" [m2]="MakerGear/M2 Rev H|rambo" [simple-metal-revd]="Printrbot/Simple Metal RevD|at90usb1286_dfu"
 [um-original-plus]="Ultimaker/Ultimaker Original Plus (2.1.1)|mega2560ext"
 [ramps-i3]="FolgerTech/i3-2020|mega2560" [replicator2]="MakerBot/Replicator 2|MightyBoard2560" )  # cr-10: too big by 436 bytes for the normal boot loader, so the board needs Optiboot for it
[ -x "$W/venv/bin/pio" ] || { python3 -m venv "$W/venv"; "$W/venv/bin/pip" -q install platformio==6.2.0; }
[ -d "$W/marlin213" ] || git clone -q --depth 1 -b 2.1.3 https://github.com/MarlinFirmware/Marlin "$W/marlin213"
[ -d "$W/cfg213" ] || git clone -q --depth 1 --filter=blob:none --sparse -b release-2.1.3 https://github.com/MarlinFirmware/Configurations "$W/cfg213"
[ $# = 0 ] && set -- "${!C[@]}"
for n in "$@"; do IFS='|' read -r cfg env <<<"${C[$n]}"; git -C "$W/cfg213" sparse-checkout add "config/examples/$cfg"
  cd "$W/marlin213"; git checkout -q -- Marlin; rm -f Marlin/_*.h; cp "$W/cfg213/config/examples/$cfg/"*.h Marlin/
  if "$W/venv/bin/pio" run -s -j4 -e "$env" > "$W/build-$n.log" 2>&1; then cp ".pio/build/$env/firmware.hex" "$here/firmware/marlin-2.1.3-$n.hex"; echo "$n: built for $env"; else echo "$n: FAILED, see $W/build-$n.log"; fi
done
