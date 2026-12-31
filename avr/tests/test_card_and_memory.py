"""The card's checksum, the settings memory of a machine file and motors that stay on: python3 tests/test_card_and_memory.py (needs gcc)."""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

SIM = Path(__file__).resolve().parents[1] / "sim"
sys.path.insert(0, str(SIM))
sys.dont_write_bytecode = True
import judge
from common import SimError, load_machine
from engines.avr import eeprom_from

READ = r"""
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include "%s"
static void sd_unknown(int c) {}
int main(int n, char **a) {
  sd_img = fopen(a[1], "rb"); sd_nblk = 8; sd_seen = calloc(8, 1); sd_cs = 0; sd_in = 1;
  uint8_t cmd[6] = {0x40 | 17, 0, 0, 2, 0, 1}; for (int i = 0; i < 6; i++) sd_byte(cmd[i]);       /* read the block at byte 512 */
  int b = 0; for (int i = 0; i < 20 && b != 0xfe; i++) b = sd_byte(0xff);
  uint16_t c = 0; for (int i = 0; i < 514; i++) { b = sd_byte(0xff); c ^= (uint16_t)b << 8; for (int k = 0; k < 8; k++) c = c & 0x8000 ? c << 1 ^ 0x1021 : c << 1; }
  return c != 0;                              /* CRC16 over block and checksum is 0 when they belong together */
}"""


class CardAndMemory(unittest.TestCase):
    def reads(self, header):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            (d / "card.img").write_bytes(bytes(i * 7 % 251 for i in range(4096)))
            (d / "sd.h").write_text(header)
            (d / "t.c").write_text(READ.replace("%s", str(d / "sd.h")))
            subprocess.run(["gcc", "-w", "-o", d / "t", d / "t.c"], check=True)
            return subprocess.run([d / "t", d / "card.img"]).returncode == 0

    def test_card_sends_the_right_checksum(self):
        h = (SIM / "avr/sdcard.h").read_text()
        self.assertTrue(self.reads(h))
        self.assertFalse(self.reads(h.replace("sd_crc(b, 512);", "sd_put(0xff); sd_put(0xff);")))      # what it sent before: a check would refuse it

    def test_eeprom(self):
        e = eeprom_from(load_machine("prusa-mk2s")["eeprom"])
        self.assertEqual((len(e), e[4087], int.from_bytes(e[4088:4090], "little", signed=True), e[3935], e[0]), (4096, 1, -156, 0, 255))
        with self.assertRaises(SimError):
            eeprom_from({"size": 16, "set": {"15": "00 00"}})

    def test_motors_that_stay_on(self):
        def run(on, held):
            return judge.motors_off(SimpleNamespace(m={"stays_on": held}, raw={"motors": {a: a in on for a in "XYZE"}}, plan={"off": set("XYZE"), "off_line": "M84"}), ["all"])
        self.assertTrue(run("Z", {"Z": "source"})[0])
        self.assertIn("Z (source)", run("Z", {"Z": "source"})[1])
        self.assertFalse(run("Z", {})[0])
        self.assertFalse(run("XZ", {"Z": "source"})[0])


if __name__ == "__main__":
    unittest.main()
