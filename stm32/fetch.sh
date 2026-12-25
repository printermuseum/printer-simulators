#!/usr/bin/env bash
# Fetch what the simulators run on into vendor/ (nothing is installed, no root). Versions and checksums are fixed.
# usage: fetch.sh [mini] [renode] [marlin]     (none = all)
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"; mkdir -p vendor/dl vendor/fw; V=$PWD/vendor
want=" ${*:-mini renode marlin} "
get() { # url sha256 name
  local f="$V/dl/$3"; [ -s "$f" ] || curl -fsSL --retry 3 -o "$f" "$1"
  echo "$2  $f" | sha256sum -c --quiet || { echo "wrong checksum: $f (delete it and run again)"; exit 1; }; }
GH=https://github.com
if [[ $want == *" mini "* ]]; then
  get $GH/vintagepc/MINI404/releases/download/dev/Mini404-dev-linux.tar.bz2 28d5ef1c5e87fb7978726bfc78ca3c027e66ec25582d44906e52c65bf90bf563 Mini404-dev-linux.tar.bz2
  U=http://archive.ubuntu.com/ubuntu/pool
  get $U/universe/g/glew/libglew2.2_2.2.0-4build1_amd64.deb ffef730aac883b1cb1641eae6149da4091a890330d786916f29ea10de362ba9e libglew.deb
  get $U/main/libj/libjpeg-turbo/libjpeg-turbo8_2.1.5-2ubuntu2_amd64.deb f68b5b23bc8a1688fb787d2aed7e2cdf895a73022f6a5025e183162dac4500b2 libjpeg8.deb
  get https://prusa-buddy-firmware-dependencies.s3.eu-central-1.amazonaws.com/bootloader-mini-2.5.0-A05C6B62-D801-4D14-9CB2-E1856AE491B4.zip 0fb79073d4fff1eaf9cfb781b810bb7850464254acf090bee4280fe963a92e7d bootloader-mini-2.5.0.zip
  for x in 6.4.2:3ee233dbb32efbe995b2894b8ed73d737830ccd52a8eb4e5f0adaae81ed1d20c 9.2.0:6da9f03ba3cf3fcfef3a254bf0566dc35de74ea061c529b23eac4a633d2f7c1d; do
    v=${x%%:*}; get $GH/prusa3d/Prusa-Firmware-Buddy/releases/download/v$v/MINI_english-german_firmware_$v.bbf "${x#*:}" MINI_english-german_firmware_$v.bbf
    cp "$V/dl/MINI_english-german_firmware_$v.bbf" "$V/fw/"; done
  rm -rf "$V/mini404"; mkdir -p "$V/mini404/lib"; tar xjf "$V/dl/Mini404-dev-linux.tar.bz2" -C "$V/mini404" --strip-components=1
  rm -rf "$V/mini404/assets"; strip "$V/mini404/qemu-system-buddy" || true
  for d in libglew libjpeg8; do t=$(mktemp -d -p "$V"); (cd "$t"; ar x "$V/dl/$d.deb"; tar xf data.tar.*; find . -name '*.so*' -exec cp -a {} "$V/mini404/lib/" \;); rm -rf "$t"; done
  bz=$(ls /usr/lib64/libbz2.so.1 /usr/lib/x86_64-linux-gnu/libbz2.so.1 2>/dev/null | head -1 || true)
  [ -n "$bz" ] || { echo "bzip2's library (libbz2.so.1) is missing on this computer"; exit 1; }; ln -sf "$bz" "$V/mini404/lib/libbz2.so.1.0"
  unzip -oqp "$V/dl/bootloader-mini-2.5.0.zip" bootloader.bin > "$V/fw/mini-bootloader-2.5.0.bin"
fi
if [[ $want == *" renode "* ]]; then
  get $GH/renode/renode/releases/download/v1.17.1/renode-1.17.1.linux-portable.tar.gz ac94177678f0ad8f76f0a95bb1b8ad666b448d9a71545b1a06c80b3a847f8d9c renode-1.17.1.tar.gz
  rm -rf "$V/renode"; mkdir -p "$V/renode"; tar xzf "$V/dl/renode-1.17.1.tar.gz" -C "$V/renode" --strip-components=1
  rm -rf "$V/renode/tests" "$V/renode/tools"
fi
if [[ $want == *" marlin "* ]]; then     # ready-made firmware files, used as they are
  R=https://raw.githubusercontent.com
  fw() { get "$1" "$2" "$3"; cp "$V/dl/$3" "$V/fw/"; }
  C=$R/CrealityOfficial/Ender-series-gdmcu/main/bin
  fw $C/Ender-3-hw4.2.2-sw2.0.8.2-gd.bin    a08f6c9d92cc6e645ef96e4207489eda75b753e972e2180b2152c6a5221f99b2 ender3-422-stock.bin
  fw $C/Ender-5pro-hw4.2.2-sw2.0.8.2-gd.bin e84ada288117d35aa6ec6cd84b8f12f92f83bf6d3faa9eebbc69f58cfc2529d0 ender5pro-422-stock.bin
  J=$GH/Jyers/Marlin/releases/download/v2.0.1; M=$GH/mriscoc/Ender3V2S1/releases/download/20260106
  fw $J/E3V2-Default-v4.2.2-v2.0.1.bin 26713639679d329da43ded500b8084eef24443669cfa12e2621bb755aec1db19 e3v2-422-jyers.bin
  fw $J/E3V2-Default-v4.2.7-v2.0.1.bin 703c43b8c60f5f800b5066d46b4477daecf83c325c22b8cfd4bc4503d23d599d e3v2-427-jyers.bin
  fw $M/Ender3V2-422-MM-MPC-20260106.bin 0dc34cf53b8f5200fda251f67edd71c73cf62afcbd0806d23d28cff3b3777948 e3v2-422-mriscoc.bin
  fw $M/Ender3V2-427-MM-MPC-20260106.bin af5a3f1ce44ec4b46a9b5d568654ccd673b7181c5339df3bd2e3b57e5fca08c7 e3v2-427-mriscoc.bin
  fw $R/bigtreetech/BIGTREETECH-SKR-mini-E3/master/firmware/V1.2/firmware.bin 8d097ba5cf48824de8c6a858ae8ae6eb60e901ccf03bc766c9a99e5700315139 skr-mini-e3-v12.bin
  fw $R/bigtreetech/BIGTREETECH-SKR-mini-E3/master/firmware/V2.0/firmware.bin 3ab2d9a95ee694c57338ac176bb4add372cc8ed366d0b45bd106c18ba2fab5ff skr-mini-e3-v20.bin
fi
if [[ $want == *" marlin "* ]]; then     # CR-6 Community firmware: one .bin out of the release's zip
  get $GH/CR6Community/Marlin/releases/download/v2.0.8.1-cr6-community-release-6.1/CF6.1.2-Final_cr6-se_4.5.2_2026-09-04.zip 5232822915b8b83ffe79376d5c59cd7ae0a191b2800cef93cf9b5d179e0bcd38 cr6-se-452-cf612.zip
  unzip -oqp "$V/dl/cr6-se-452-cf612.zip" '*/Motherboard firmware/firmware-20210604-165244.bin' > "$V/fw/cr6-se-452-cf612.bin"
fi
echo "vendor/ is ready: $(du -sh "$V" | cut -f1)"
