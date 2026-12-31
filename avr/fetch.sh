#!/usr/bin/env bash
# Fetch the makers' own firmware files from their own repositories into firmware/. Fixed commits, checked by SHA-256.
# Nothing is installed. The official Marlin files are not downloads: build/build-marlin.sh builds them from Marlin's source.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"; mkdir -p firmware
get() { # name sha256 url
  [ -s "firmware/$1" ] || curl -fsSL --retry 3 -o "firmware/$1" "$3"
  echo "$2  firmware/$1" | sha256sum -c --quiet || { echo "wrong checksum: firmware/$1 (delete it and run again)"; exit 1; }
  echo "ok $1"; }
zipped() { # name sha256 url file-in-the-zip
  [ -s "firmware/$1" ] || { curl -fsSL --retry 3 -o firmware/tmp.zip "$3"; python3 -c 'import sys, zipfile; sys.stdout.buffer.write(zipfile.ZipFile("firmware/tmp.zip").read(sys.argv[1]))' "$4" > "firmware/$1"; rm firmware/tmp.zip; }
  get "$1" "$2" "$3"; }
R=https://raw.githubusercontent.com
P=$R/Printrbot/printrboardmodernmarlin/a5093a4556eab33b10cf0c2d0884b2208c46d40f
get printrbot-revf-play-1.0.hex             264b32d2dc14187120501b025dd6b97944508ba2b3d1bb7e11883f809f9afd78 $P/Play/RevFv1.0_Printrbot_Play.hex
get printrbot-revd-simple-metal.hex         096a61aa674bf78fa00b7a44e1dc28d73d7674b25931ce09e3f2c0532e49df34 $P/Simple_Metal/RevD-Simple_Metal.hex
get printrbot-revf-simple-metal-1.0.hex     a65bc535298d8b96b0d4871a3030b1542d48faaac7a221c4b37c48eb157245d1 $P/Simple_Metal/RevFv1.0_Printrbot_Simple_Metal_.hex
get printrbot-revb-simple-metal-hb-0.3.hex  ad1e05c40a79debb010b02dc8ef968267ed595cfb21bd0e08afd33c90233b16c $P/Archive/RevB_SimpleMetalHB_LCD_SD_Marlin119-v0.3.hex
get ender3-creality-1.1.6.hex               b9798a35c28c7c925b02dd333d8bc814012684a024a7901c62f3e1cb468cad99 "$R/Creality3DPrinting/Ender-3/88c7758cea9d0d00a54fdb238bedb3b33425f409/Ender-3%20Firmware%20(Marlin)/Ender-3%20(includes%20power%20failure%20resume-%20English)/Ender-3-Eng-1.1.6.hex"
get cr10-creality-1.1.2.hex                 4bee94eb6346384d186fe3399293c5733e6189721d6f9bf66296a82a48f43341 $R/Creality3DPrinting/CR10-Melzi-1.1.2/040c6b2b63ea1618794a500ac24f73666c42071f/Firmware/CR-10-English.hex
get cr10s-creality-factory.hex              8eef8c3af0a73f9e5138b8c57eb4b052a073461ebb73e690d4cf8e45c99b0b45 "$R/Creality3DPrinting/CR-10S/e0c5b1cb49a90b703fe86c5f1acc22cc13462382/CR-10s%20Firmware%20(Marlin)/CR10S-Factory-Thermal.hex"
get ultimaker-umop-250000.hex               65c502616258695a3cfb78a2c74d3c28f5900dae31ac410dd2691535be1e39fb $R/Ultimaker/cura-binary-data/672b971f226c9313417e3601e854a89dcb657964/cura/resources/firmware/MarlinUltimaker-UMOP-250000.hex
zipped prusa-mk2-rambo13a-3.2.3.hex         b2924d7fc346fdf56ef62deb2c6142562bd352ac91d4d5f70b1244b9e04e6c17 https://cdn.prusa3d.com/downloads/firmware/prusa3d_fw_3_2_3_MK2_MK2MMU.zip MK2/1_75mm_MK2-RAMBo13a-E3Dv6full.hex
