# 32-bit boards: Prusa MINI, Creality and BTT

The unmodified firmware file runs on a simulated processor (MINI404 for the MINI, Renode for the others).

```
./fetch.sh                 # emulators and firmware into vendor/, checksums fixed (about 330 MB)
sim/sim list
sim/sim run ender3-422 --scenario home --out out/x
sim/sim run ender3-422 --gcode my.gcode --scenario print --out out/x
tests/run-all.sh           # quick tests; --all for the long ones
```

The table says what worked in the job that wrote the simulator. It was not all run again for this copy.

## Machines

| Machine | Firmware | Level | Works | Doesn't | Never run (not "fine") |
|---|---|---|---|---|---|
| `prusa-mini`, `prusa-mini-920`: MINI+, Buddy board | Prusa 6.4.2, 9.2.0 | A | all scenarios; stick, screen, knob, PrusaLink | restart with kept settings | - |
| `ender3-422`: Ender 3, board 4.2.2 | Creality 2.0.8.2 | A | all scenarios; card | its screen isn't drawn | - |
| `ender5-pro-422`: Ender 5 Pro, board 4.2.2 | Creality 2.0.8.2 | A | boot, heat | **home fails, and it should: this file doesn't fit the printer** , so nothing can be printed; board 4.2.7, see below | card, pause, all sensor and switch faults |
| `ender3v2-422-jyers` | Jyers 2.0.1 | A | boot, home, print | screen: its texts are in the events, no picture | heat, card, no-newline, pause, all sensor and switch faults |
| `ender3v2-427-jyers` | Jyers 2.0.1 | A | boot, home | same | print, and the same as above |
| `ender3v2-422-mriscoc`, `-427-mriscoc` | mriscoc 20260106 | A | boot, home | same | same |
| `skr-mini-e3-v20`: SKR Mini E3 V2.0 | BTT, repository file | A | all scenarios; card; its TMC2209 drivers answer | USB plug (it talks over the TFT plug) | - |
| `skr-mini-e3-v12`: SKR Mini E3 V1.2 | BTT 2.0.7.2 | A | boot, home, heat, sd, sensor faults; its TMC2209 drivers answer | same | print over the serial line, no-newline, pause, switch faults |
| `cr6-se-452`: CR-6 SE, board 4.5.2 | Community 6.1.2 | A | boot, home, print | strain gauge is a plain switch at Z 0; its touch screen is left out | heat, card, no-newline, pause, all sensor and switch faults |
| `ender3-422-other-drivers` | Creality 2.0.8.2 | A | wrong pair on purpose: must fail | | all but home |

"Works" means: ran at least once and ended as `tests/list.txt` says. **Which of those runs were made with the files as they are now, and which with an earlier version, stands in CHECKS.txt.**

CHECKS.txt has the real output, FINDINGS.md what the firmwares do wrong.

## Scenarios

`boot home heat print sd no-newline pause-resume sensor-out sensor-broken switch-inverted switch-dead`, and two of our own: `bed-low`, `after-home`. Each file in `scenarios/` says what a good firmware does. A BAD run can be a finding about the firmware and not a broken test; `tests/list.txt` names the ones known.

