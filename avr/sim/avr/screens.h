/* screens.h - the display controllers, fed by the real pins, so the screen shows what the owner would see.
 *   ST7920  128x64 graphic, 3 wire (RepRapDiscount full graphic, Creality CR-10/Ender 3 stock display)
 *   HD44780 20x4 text, 4 bit parallel (RepRapDiscount smart controller, Ultimaker controller) */
#ifndef SCREENS_H
#define SCREENS_H
static uint8_t gd[64][32], dd[128], cg[128]; static int st_cs, st_d, st_ck, st_n, st_rs, st_nib, st_hi, st_re, st_mode, st_x, st_y, st_ylatch, st_ac, st_byte; static int scr_dirty; static unsigned long st_writes;
static void st_cmd(int v) {
  if ((v & 0xE0) == 0x20) { st_re = v >> 2 & 1; return; }
  if (st_re) { if (v & 0x80) { if (!st_ylatch) { st_y = v & 63; st_ylatch = 1; } else { st_x = (v & 15) * 2; st_ylatch = 0; st_mode = 1; } } return; }
  if (v & 0x80) { st_ac = (v & 0x7f) * 2; st_mode = 0; } else if (v & 0x40) { st_ac = (v & 0x3f) * 2; st_mode = 2; }
  else if (v == 1) { memset(dd, ' ', sizeof dd); st_ac = 0; st_mode = 0; scr_dirty = 1; } else if ((v & 0xFE) == 2) { st_ac = 0; st_mode = 0; }
}
static void st_data(int v) {
  st_writes++;
  if (st_mode == 1) { if (gd[st_y][st_x] != v) { gd[st_y][st_x] = v; scr_dirty = 1; } st_x = (st_x + 1) & 31; }
  else if (st_mode == 0) { int a = st_ac++ & 127; if (dd[a] != v) { dd[a] = v; scr_dirty = 1; } } else cg[st_ac++ & 127] = v;
}
static void st_edge(void) { /* rising clock */
  if (!st_cs) return; st_byte = (st_byte << 1 | st_d) & 0xff; if (++st_n < 8) return; st_n = 0;
  if ((st_byte & 0xF8) == 0xF8) { st_rs = st_byte >> 1 & 1; st_nib = 0; return; }
  if (!st_nib) { st_hi = st_byte & 0xF0; st_nib = 1; } else { st_nib = 0; int v = st_hi | st_byte >> 4; if (st_rs) st_data(v); else st_cmd(v); }
}
static uint8_t hd[128]; static int hd_rs, hd_en, hd_d[4], hd_ac, hd_4, hd_hi = -1, hd_cg;
static void hd_byte(int rs, int v) {
  if (rs) { if (hd_cg) { hd_cg = 1; return; } if (hd[hd_ac & 127] != v) { hd[hd_ac & 127] = v; scr_dirty = 1; } hd_ac++; return; }
  if (v & 0x80) { hd_ac = v & 0x7f; hd_cg = 0; } else if (v & 0x40) hd_cg = 1; else if (v == 1) { memset(hd, ' ', sizeof hd); hd_ac = 0; hd_cg = 0; scr_dirty = 1; } else if ((v & 0xFE) == 2) { hd_ac = 0; hd_cg = 0; }
}
static void hd_fall(void) {
  int n = hd_d[0] | hd_d[1] << 1 | hd_d[2] << 2 | hd_d[3] << 3;
  if (!hd_4) { if (n == 2 && !hd_rs) hd_4 = 1; return; }
  if (hd_hi < 0) hd_hi = n; else { int v = hd_hi << 4 | n; hd_hi = -1; hd_byte(hd_rs, v); }
}
#endif
