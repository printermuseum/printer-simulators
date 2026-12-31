# Sources and licences

Nothing below is stored in this repository. The scripts fetch it at fixed commits or versions.

| What | From | Licence | Used by |
|---|---|---|---|
| simavr, commit 56ceb63 | github.com/buserror/simavr | GPL-3.0 | avr: the processor. `avr/sim/avr/sim_usb1286.c` and `simavr-timer-enable.patch` are additions to it |
| avr-gcc 7.3.0 headers | downloads.arduino.cc | GPL; avr-libc modified BSD | avr: register names |
| Marlin 2.1.3 and its example configurations | github.com/MarlinFirmware | GPL-3.0 | avr: built by `build/build-marlin.sh` |
| PlatformIO 6.2.0 | PyPI | Apache-2.0 | avr: building Marlin |
| Printrbot firmware | github.com/Printrbot/printrboardmodernmarlin | GPL-3.0 (Marlin) | avr |
| Creality Ender-3, CR-10, CR-10S firmware | github.com/Creality3DPrinting | GPL-3.0 (Marlin) | avr |
| Ultimaker Original+ firmware | github.com/Ultimaker/cura-binary-data | GPL-3.0 (Marlin) | avr |
| Prusa i3 MK2S firmware 3.2.3 | cdn.prusa3d.com; source github.com/prusa3d/Prusa-Firmware, branch MK2 | GPL-3.0 (Marlin) | avr |
| MakerGear M2 source | github.com/MakerGear/m2firmware | GPL-3.0 (Marlin) | avr: `build/build-makergear.sh` |
| Klipper f80637c | github.com/Klipper3d/klipper | GPL-3.0 | klipper |
| Moonraker 37f11fc | github.com/Arksine/moonraker | GPL-3.0 | klipper |
| Mainsail 2.20.0 | github.com/mainsail-crew/mainsail | GPL-3.0 | klipper |
| `klipper/completions/mainsail/mainsail.cfg` (stored here) | github.com/mainsail-crew/mainsail-config | GPL-3.0 | klipper |
| `klipper/configs/voron24-ldo/printer.cfg` (stored here) | github.com/MotorDynamicsLab/LDOVoron2 | GPL-3.0 | klipper |
| SKR Mini E3 V2 pin names (stored here) | Klipper's generic config for the board | GPL-3.0 | klipper |
| Arm GNU toolchain 14.2.rel1 | developer.arm.com | GPL-3.0 with runtime exception | klipper: building firmware |
| MINI404 (QEMU fork) | github.com/vintagepc/MINI404 | GPL-2.0 or later; Buddy parts GPL-3.0 | stm32 |
| Renode 1.17.1 | github.com/renode/renode | MIT | stm32 |
| libglew, libjpeg-turbo | archive.ubuntu.com | BSD/MIT; IJG | stm32: for MINI404 |
| Prusa MINI firmware and bootloader | github.com/prusa3d/Prusa-Firmware-Buddy, Prusa's dependency server | GPL-3.0; bootloader as Prusa publishes it | stm32 |
| Creality, Jyers, mriscoc, BTT and CR-6 community firmware | their GitHub releases, see `stm32/fetch.sh` | GPL-3.0 (Marlin) | stm32 |

The simulator code itself was written by AI agents for this project. The same job had notes from Foreman (github.com/Hellsparks/Foreman, GPL-3.0) about how other printer simulators behave; thank you to its author. No code from it is listed as used here.
