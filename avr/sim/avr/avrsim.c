/* avrsim.c - runs an UNMODIFIED AVR printer firmware (.hex) on a simulated processor (simavr) that is wired
 * to a printer: motors and drivers, end switches, heaters with sensors, fans, SD card, screen and the host
 * at the other end of the USB lead. Nothing about any printer is in this file: it all comes from the
 * run file that sim/engines/avr.py makes from machines/NAME.toml and scenarios/NAME.toml.
 * Usage: avrsim run.cfg events.jsonl raw.json [eeprom-out.bin]          GPL-3.0 (as simavr)                              */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
#include "sim_avr.h"
#include "sim_hex.h"
#include "avr_ioport.h"
#include "avr_spi.h"
#include "avr_uart.h"
#include "avr_adc.h"
#include "avr_usb.h"
#include "avr_eeprom.h"
#include "avr_twi.h"
#include "physics.h"
#include "sdcard.h"
#include "screens.h"

static avr_t *avr; static double hz = 16e6; static FILE *ev;
static avr_cycle_count_t before; /* cycles before the last reset: simavr counts from 0 again */
static double now(void) { return avr ? (before + avr->cycle) / hz : 0; }

/* ---------- events ---------- */
static void ev_open(const char *kind) { fprintf(ev, "{\"t\": %.4f, \"kind\": \"%s\"", now(), kind); }
static void ev_str(const char *k, const char *s) {
  fprintf(ev, ", \"%s\": \"", k);
  for (; *s; s++) { unsigned char c = *s; if (c == '"' || c == '\\') fprintf(ev, "\\%c", c); else if (c < 32 || c > 126) fputc('?', ev); else fputc(c, ev); }
  fputc('"', ev);
}
static void ev_f(const char *fmt, ...) { va_list a; va_start(a, fmt); vfprintf(ev, fmt, a); va_end(a); }
static void ev_end(void) { fputs("}\n", ev); }
static int nfault; static void fault(const char *what, const char *detail) { nfault++; ev_open("fault"); ev_str("what", what); if (detail && *detail) ev_str("detail", detail); ev_end(); }
static void sd_unknown(int c) { char b[40]; sprintf(b, "command %d", c); fault("sd-unknown-command", b); }

/* ---------- pins ---------- */
typedef struct { char port; int bit; } pin_t;
static pin_t P(const char *s) { pin_t p = {0, 0}; if (s && s[0] == 'P' && s[1] >= 'A' && s[1] <= 'L') { p.port = s[1]; p.bit = atoi(s + 2); } else if (s && strcmp(s, "-")) { fprintf(stderr, "bad pin %s\n", s); exit(2); } return p; }
static avr_irq_t *irq(pin_t p) { avr_irq_t *i = avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(p.port), p.bit); if (!i) { fprintf(stderr, "no pin P%c%d\n", p.port, p.bit); exit(2); } return i; }
static uint8_t xmask[16], xval[16]; static void drive(pin_t p, int v);
static void redrive(void) { for (int k = 0; k < 16; k++) for (int b = 0; b < 8; b++) if (xmask[k] >> b & 1) { pin_t p = {'A' + k, b}; drive(p, xval[k] >> b & 1); } }
/* a wire from outside that drives the pin, whatever pull-up the firmware sets */
static void drive(pin_t p, int v) {
  if (!p.port) return; int k = p.port - 'A'; xmask[k] |= 1 << p.bit; xval[k] = (xval[k] & ~(1 << p.bit)) | (v ? 1 << p.bit : 0);
  avr_ioport_external_t e = {.name = p.port, .mask = xmask[k], .value = xval[k]}; avr_ioctl(avr, AVR_IOCTL_IOPORT_SET_EXTERNAL(p.port), &e); avr_raise_irq(irq(p), v ? 1 : 0);
}

/* ---------- axes and motors ---------- */
#define MAXA 8
static axis_t ax[MAXA]; static int nax; static switch_t sw[16]; static pin_t swp[16]; static int nsw;
typedef struct { int axis, neg, act, dir, step, on; pin_t ps, pd, pe; char name[8]; } motor_t;
static motor_t mo[MAXA]; static int nmo; static double last_step; static int limits_on = 1;
/* A switch contact to ground beats the processor's own output: the pin then reads low even if the firmware drives it high (simavr would read back the output). */
static uint8_t gmask[16], gtold[16]; static avr_io_read_t gread[16]; static void *gparam[16];
static int pin_io(int k) { static const short a[12] = {0x20, 0x23, 0x26, 0x29, 0x2c, 0x2f, 0x32, 0x100, 0, 0x103, 0x106, 0x109}; return a[k] - 32; } /* PINA to PINL, there is no I */
static uint8_t ground_read(struct avr_t *a, avr_io_addr_t addr, void *param) {
  int k = (int)(intptr_t)param; uint8_t v = gread[k](a, addr, gparam[k]), low = gmask[k] & xmask[k] & ~xval[k], hit = low & a->data[addr + 1] & a->data[addr + 2] & ~gtold[k];
  if (hit) for (int b = 0; b < 8; b++) if (hit >> b & 1) { gtold[k] |= 1 << b; char d[90]; sprintf(d, "firmware drives P%c%d high while the switch on it connects it to ground", 'A' + k, b); fault("pin-short", d); }
  v &= ~low; a->data[addr] = v; return v;
}
static void ground(pin_t p) {
  if (!p.port) return; int k = p.port - 'A', io = pin_io(k); gmask[k] |= 1 << p.bit;
  if (!gread[k]) { gread[k] = avr->io[io].r.c; gparam[k] = avr->io[io].r.param; avr->io[io].r.c = ground_read; avr->io[io].r.param = (void *)(intptr_t)k; }
}
/* BLTouch: a probe with its own small brain. Servo pulses are its orders (angle: 10 pin down, 90 pin up, 160 reset; others ignored); touching the bed pulls the pin
   up and gives a 10 ms pulse; a pin that cannot come down (bed too near) is an alarm: the output stays on until the reset order. From Antclabs' published manual. */
static struct { int sw, down, alarm; pin_t servo; double rise, last, pulse; int ang; } bl = {.sw = -1};
static void bl_state(const char *s) { ev_open("endstop"); ev_str("name", sw[bl.sw].name); ev_f(", \"closed\": %s", sw[bl.sw].closed == 1 ? "true" : "false"); ev_str("pin", s); ev_end(); }
static int bl_out(void) {
  int touch = switch_closed(&sw[bl.sw], ax); double t = now();
  if (bl.down && touch) { bl.down = 0; bl.pulse = t + 0.010; bl_state("touched, up"); }
  return bl.alarm || t < bl.pulse;
}
static void on_servo(avr_irq_t *i, uint32_t v, void *p) {
  double t = now(); if (v & 1) { bl.rise = t; return; } if (!bl.rise) return; int a = (int)(((t - bl.rise) * 1e6 - 544) / 1856 * 180 + 0.5); bl.rise = 0;
  if (t - bl.last < 0.06 && abs(a - bl.ang) < 5) { bl.last = t; return; } bl.last = t; bl.ang = a; if (sw[bl.sw].mode == W_DEAD) return;
  if (abs(a - 10) < 8) { if (bl.alarm) return; if (switch_closed(&sw[bl.sw], ax)) { bl.alarm = 1; bl_state("alarm: no room to come down"); } else { bl.down = 1; bl_state("down"); } }
  else if (abs(a - 90) < 8) { if (bl.down) bl_state("up"); bl.down = 0; }
  else if (abs(a - 160) < 6) { bl.down = bl.alarm = 0; bl_state("reset"); }
}
static void switches(void) { for (int i = 0; i < nsw; i++) { int c = i == bl.sw ? bl_out() : switch_closed(&sw[i], ax); if (c != sw[i].closed) { sw[i].closed = c; drive(swp[i], c ? sw[i].level_closed : !sw[i].level_closed); ev_open("endstop"); ev_str("name", sw[i].name); ev_f(", \"closed\": %s", c ? "true" : "false"); ev_end(); } } }
static void on_dir(avr_irq_t *i, uint32_t v, void *p) { mo[(long)p].dir = v & 1; }
static void on_en(avr_irq_t *i, uint32_t v, void *p) { motor_t *m = &mo[(long)p]; int on = (int)(v & 1) == m->act; if (on != m->on) { m->on = on; ev_open("motor"); ev_str("axis", m->name); ev_f(", \"on\": %s", on ? "true" : "false"); ev_end(); } }
/* The plate: Z 0 is the height at which the nozzle touches it. Lower than bed_tol below it, while the nozzle stands over the plate, is fault "hit-bed" (once each time
   it goes down). The nozzle is not stopped there: a real plate sits on springs; the frame stop below it is the end. X, Y, Z are the first three axes. */
static struct { int on, in; double x0, x1, y0, y1, tol, low; } bd;
static void bed_touch(void) {
  double x = axis_mm(&ax[0]), y = axis_mm(&ax[1]), z = axis_mm(&ax[2]); if (z >= 0) { bd.in = 0; return; } if (x < bd.x0 || x > bd.x1 || y < bd.y0 || y > bd.y1) return;
  if (z < bd.low) bd.low = z; if (z >= -bd.tol || bd.in) return; bd.in = 1;
  char d[90]; sprintf(d, "nozzle below the plate at X %.1f Y %.1f", x, y); nfault++; ev_open("fault"); ev_str("what", "hit-bed"); ev_str("axis", "Z"); ev_f(", \"pos\": %.3f", z); ev_str("detail", d); ev_end();
}
static void on_step(avr_irq_t *i, uint32_t v, void *p) {
  motor_t *m = &mo[(long)p]; int b = v & 1; if (b == m->step) return; m->step = b; if (!b) return;
  axis_t *a = &ax[m->axis]; last_step = now(); if (!m->on) { a->offsteps++; return; }
  if (axis_step(a, m->dir == m->neg ? -1 : 1) && limits_on) { char d[60]; sprintf(d, "%s at %.2f mm", a->name, axis_mm(a)); nfault++; ev_open("fault"); ev_str("what", "hit-frame"); ev_str("axis", a->name); ev_f(", \"pos\": %.3f", axis_mm(a)); ev_str("detail", d); ev_end(); }
  double x = axis_mm(a); if (x < a->rmin) a->rmin = x; if (x > a->rmax) a->rmax = x;
  if (a->limited) switches(); if (bd.on && a->limited) bed_touch();
}

/* ---------- heaters, fans ---------- */
typedef struct { pin_t p; int act, lvl; double t0, on; int com, shift, ocr; } out_t; /* a pin that is switched, by hand or by a timer */
static void on_out(avr_irq_t *i, uint32_t v, void *p) { out_t *o = p; int b = v & 1; if (b == o->lvl) return; if (o->lvl == o->act) o->on += now() - o->t0; o->t0 = now(); o->lvl = b; }
static void out_pwm(out_t *o, const char *s) { /* "3B": this pin is output B of timer 3 */
  static const int tccr[6] = {0x44, 0x80, 0xB0, 0x90, 0xA0, 0x120}, ocr[6] = {0x47, 0x88, 0xB3, 0x98, 0xA8, 0x128};
  if (s[0] == '-') return; int t = s[0] - '0', c = s[1] - 'A'; o->com = tccr[t]; o->shift = 6 - 2 * c; o->ocr = ocr[t] + c * (t == 0 || t == 2 ? 1 : 2);
}
static double out_duty(out_t *o, double dt) {
  double x = o->on + (o->lvl == o->act ? now() - o->t0 : 0); o->on = 0; o->t0 = now(); x /= dt; if (x > 1) x = 1;
  if (o->com && (avr->data[o->com] >> o->shift & 2)) { int wide = o->com != 0x44 && o->com != 0xB0, top = 255; uint8_t a = avr->data[o->com], b = avr->data[o->com + 1];
    if (wide && (b & 0x10)) top = avr->data[o->com + 6] | avr->data[o->com + 7] << 8; else if (wide && (a & 3) == 3) top = 1023; else if (wide && (a & 3) == 2) top = 511;
    int v = avr->data[o->ocr] | (wide ? avr->data[o->ocr + 1] << 8 : 0); x = top ? (double)v / top : 0; if (x > 1) x = 1; if ((a >> o->shift & 3) == 3) x = 1 - x; }
  return x;
}
static heater_t he[8]; static out_t ho[8]; static int hadc[8], nhe; static double hduty[8], hshow[8]; static char hfan[8][24];
static struct { char name[24]; double duty, shown; } fa[6]; static out_t fo[6]; static int nfa;

/* ---------- lead to the host: UART or the chip's own USB ---------- */
static avr_irq_t *u_in; static int uart = -1, usb; static double baud = 115200, bytetime; static char line[700]; static int ln;
static char tx[2000]; static int ti, tl; static double tnext, askpurge_t; static int okwait, halted, restarts, lines_in; static char want[80]; static int got; static int baud_seen, seen_start, ask108, askpurge; /* ask108: it parked and says 'Send M108 to resume' */
static int live; static char said[8000]; static int saidn; /* live: another program gives the steps on stdin and gets one line of state after each */
static void rxline(void) {
  line[ln] = 0; ln = 0; if (!line[0]) return; if (live && saidn < 7000) saidn += snprintf(said + saidn, 720, "%s%s", saidn ? "\\n" : "", line); lines_in++; ev_open("serial"); ev_str("dir", "out"); ev_str("line", line); ev_end();
  if (!strncmp(line, "ok", 2) && okwait > 0) okwait--;
  if (!strcmp(line, "start")) { if (seen_start++ && !restarts) { restarts++; fault("firmware-restarted", ""); okwait = 0; } }
  if (strstr(line, "M108") || strstr(line, "Press button to resume")) ask108 = 1; if (strstr(line, "button PurgeMore")) askpurge = 1, askpurge_t = now();
  if (strstr(line, "rinter halted") || strstr(line, "kill() called")) halted = 1;
  if (want[0] && strstr(line, want)) { got = 1; want[0] = 0; }
}
static void check_baud(void) {
  static const int r[4] = {0xC0, 0xC8, 0xD0, 0x130}; int a = r[uart]; int ub = avr->data[a + 4] | (avr->data[a + 5] & 15) << 8; double b = hz / ((avr->data[a] & 2 ? 8. : 16.) * (ub + 1)); baud_seen = 1;
  if (b / baud > 1.04 || b / baud < 0.96) { char d[80]; sprintf(d, "firmware talks at %.0f, host at %.0f", b, baud); fault("baud-mismatch", d); }
}
static int s3g; static void s3byte(uint8_t v);
static void rxbyte(uint8_t v) { if (s3g) { s3byte(v); return; } if (v == '\r') return; if (v == '\n' || ln > 690) rxline(); else line[ln++] = (v >= 32 && v < 127) ? v : '?'; }
static void on_uart(avr_irq_t *i, uint32_t v, void *p) { if (!baud_seen) check_baud(); rxbyte(v); }
/* USB: this plays the computer: bus reset, address, configuration, line coding, "port is open", then bulk transfers */
static int us_state, ep_in = -1, ep_out = -1; static double us_t; static uint8_t us_buf[512]; static int us_n, us_try, us_attached;
static void on_attach(avr_irq_t *i, uint32_t v, void *p) { us_attached = v; us_state = 0; us_t = now() + 0.1; }
static int us_io(int ctl, int pipe, uint8_t *b, uint32_t *n) { struct avr_io_usb d = {pipe, *n, b}; int r = avr_ioctl(avr, ctl, &d); *n = d.sz; return r; }
static void usb_poll(void) {
  static uint8_t dev[8] = {0x80, 6, 0, 1, 0, 0, 18, 0}, cfg[8] = {0x80, 6, 0, 2, 0, 0, 255, 0}, adr[8] = {0, 5, 5, 0, 0, 0, 0, 0}, set[8] = {0, 9, 1, 0, 0, 0, 0, 0}, lc[8] = {0x21, 0x20, 0, 0, 0, 0, 7, 0}, dtr[8] = {0x21, 0x22, 3, 0, 0, 0, 0, 0};
  static uint8_t lcd[7] = {0, 0xC2, 1, 0, 0, 0, 8}; uint8_t *su[6] = {dev, cfg, adr, set, lc, dtr}; double t = now(); uint32_t n; int r;
  if (!us_attached || t < us_t) return; us_t = t + 0.0005;
  if (us_state == 0) { if (avr_ioctl(avr, AVR_IOCTL_USB_RESET, NULL) == 0) { us_state = 1; us_t = t + 0.05; } return; }
  if (us_state < 100) { int k = (us_state - 1) / 4, ph = (us_state - 1) % 4; uint8_t *s = su[k]; int in = s[0] & 0x80, len = s[6];
    if (ph == 0) { n = 8; r = us_io(AVR_IOCTL_USB_SETUP, 0, s, &n); if (r == 0) { us_state++; us_n = 0; us_try = 0; } }
    else if (ph == 1) { if (!len) { us_state++; return; }
      if (in) { n = 64; r = us_io(AVR_IOCTL_USB_READ, 0, us_buf + us_n, &n); if (r == 0) { us_n += n; int full = k ? (us_n >= 4 ? us_buf[2] | us_buf[3] << 8 : 999) : 18; if (us_n >= full || us_n >= 400) us_state++; else if (n == 0) us_state++; } }
      else { n = 7; r = us_io(AVR_IOCTL_USB_WRITE, 0, lcd, &n); if (r == 0) us_state++; } }
    else if (ph == 2) { uint8_t z[64]; n = 0; if (in) r = us_io(AVR_IOCTL_USB_WRITE, 0, z, &n); else { n = 64; r = us_io(AVR_IOCTL_USB_READ, 0, z, &n); } if (r == 0) us_state++; }
    else { if (k == 1) for (int i = 0; i + 1 < us_n && us_buf[i]; i += us_buf[i]) if (us_buf[i + 1] == 5 && (us_buf[i + 3] & 3) == 2) { if (us_buf[i + 2] & 0x80) ep_in = us_buf[i + 2] & 15; else ep_out = us_buf[i + 2]; }
      us_state++; us_t = t + 0.002; if (k == 5) { us_state = 100; ev_open("serial"); ev_str("dir", "link"); ev_str("line", "USB port open"); ev_end(); if (ep_in < 0 || ep_out < 0) fault("usb-no-endpoints", ""); } }
    if (++us_try > 4000) { us_try = 0; char d[60]; sprintf(d, "request %d, phase %d", k, ph); fault("usb-setup-failed", d); us_attached = 0; } return; }
  uint8_t b[256]; for (int k = 0; k < 4; k++) { n = 256; r = us_io(AVR_IOCTL_USB_READ, ep_in, b, &n); if (r || !n) break; for (uint32_t i = 0; i < n; i++) rxbyte(b[i]); }
  if (ti < tl) { n = tl - ti; if (n > 16) n = 16; if (us_io(AVR_IOCTL_USB_WRITE, ep_out, (uint8_t *)tx + ti, &n) == 0) ti += n; }
}
static int link_open(void) { return usb ? us_state == 100 : 1; }
#include "mighty.h"
static void hsend(const char *s, int wait) { if (s3g) { if (wait) okwait++; ev_open("serial"); ev_str("dir", "in"); ev_str("line", s); ev_str("via", "s3g"); ev_end(); s3send(s); return; } if (ti >= tl) ti = tl = 0; int n = strlen(s); if (tl + n + 2 > (int)sizeof tx) return; memcpy(tx + tl, s, n); tl += n; tx[tl++] = '\n'; if (wait) okwait++; ev_open("serial"); ev_str("dir", "in"); ev_str("line", s); ev_end(); }

/* ---------- DWIN touch screen on a second UART (Wanhao i3 Plus) ---------- */
static avr_irq_t *dw_in; static uint8_t dwf[300], dwq[256]; static int dwl, dwh, dwt, dwpage = -1; static double dwnext; static uint8_t dwram[131072];
static void dwput(int b) { dwq[dwt++ & 255] = b; }
static void on_dwin(avr_irq_t *i, uint32_t v, void *p) {
  if (dwl == 0 && v != 0x5a) return; if (dwl == 1 && v != 0xa5) { dwl = 0; return; } dwf[dwl++] = v;
  if (dwl >= 4 && dwl == dwf[2] + 3) { int a = dwf[4] << 8 | dwf[5];
    if (dwf[3] == 0x80 && dwf[4] == 3) { int pg = dwf[5] << 8 | dwf[6]; if (pg != dwpage) { dwpage = pg; ev_open("screen"); ev_f(", \"page\": %d", pg); ev_end(); } }
    else if (dwf[3] == 0x82) { for (int k = 6; k < dwl; k++) dwram[(a * 2 + k - 6) & 131071] = dwf[k]; }
    else if (dwf[3] == 0x83) { int n = dwf[6]; dwput(0x5a); dwput(0xa5); dwput(4 + 2 * n); dwput(0x83); dwput(dwf[4]); dwput(dwf[5]); dwput(n); for (int k = 0; k < 2 * n; k++) dwput(0); }
    else if (dwf[3] == 0x81) { int n = dwf[5]; dwput(0x5a); dwput(0xa5); dwput(3 + n); dwput(0x81); dwput(dwf[4]); dwput(n); for (int k = 0; k < n; k++) dwput(0); }
    dwl = 0; } if (dwl >= 299) dwl = 0;
}
/* ---------- wired screens ---------- */
static int scr; static void on_lcd(avr_irq_t *i, uint32_t v, void *p) { long k = (long)p; int b = v & 1;
  if (scr == 1) { if (k == 0) { if (b != st_cs) { st_cs = b; st_n = 0; st_nib = 0; } } else if (k == 1) st_d = b; else { if (b && !st_ck) st_edge(); st_ck = b; } }
  else { if (k == 0) hd_rs = b; else if (k == 1) { if (!b && hd_en) hd_fall(); hd_en = b; } else hd_d[k - 2] = b; } }
static void show(void) {
  if (!scr_dirty) return; scr_dirty = 0; ev_open("screen");
  if (scr == 2) { static const int r[4] = {0, 0x40, 0x14, 0x54}; ev_f(", \"text\": ["); for (int k = 0; k < 4; k++) { ev_f("%s\"", k ? ", " : ""); for (int c = 0; c < 20; c++) { int ch = hd[(r[k] + c) & 127]; if (ch == '"' || ch == '\\') ch = '\''; ev_f("%c", ch >= 32 && ch < 127 ? ch : ch == 0 ? ' ' : '#'); } ev_f("\""); } ev_f("]"); }
  else { static const int r[4] = {0, 32, 16, 48}; int any = 0; for (int k = 0; k < 64; k++) if (dd[k] > 32) any = 1;
    if (any) { ev_f(", \"text\": ["); for (int k = 0; k < 4; k++) { ev_f("%s\"", k ? ", " : ""); for (int c = 0; c < 16; c++) { int ch = dd[(r[k] + c) & 127]; if (ch == '"' || ch == '\\') ch = '\''; ev_f("%c", ch >= 32 && ch < 127 ? ch : ch == 0 ? ' ' : '#'); } ev_f("\""); } ev_f("]"); }
    ev_f(", \"w\": 128, \"h\": 64, \"bitmap\": \""); for (int y = 0; y < 64; y++) for (int x = 0; x < 16; x++) ev_f("%02x", y < 32 ? gd[y][x] : gd[y - 32][x + 16]); ev_f("\""); }
  ev_end();
}
/* ---------- card on SPI ---------- */
static avr_irq_t *spi_in; static pin_t sd_det; static int sd_detlvl;
static void on_spi(avr_irq_t *i, uint32_t v, void *p) { avr_raise_irq(spi_in, sd_byte(v)); }
static void on_cs(avr_irq_t *i, uint32_t v, void *p) { sd_cs = v & 1; if (sd_cs) sd_cn = 0; }

/* ---------- what the person at the printer does ---------- */
static char *op[4000]; static int nop, cur; static double op_t = -1, limit = 600; static FILE *st; static int st_sent, st_total, st_acked, st_done; static char st_path[600]; static FILE *st_held; static pin_t btn; static double btn_t = -1;
static int find_h(const char *n) { for (int i = 0; i < nhe; i++) if (!strcmp(he[i].name, n)) return i; fprintf(stderr, "no heater %s\n", n); exit(2); }
static void next(void) { cur++; op_t = -1; }
static long tr_n[12][8]; static int tr_on; /* "trace": counts the changes of every pin between two notes, to find out which pin does what on an unknown board */
static void on_trace(avr_irq_t *i, uint32_t v, void *p) { ((long *)p)[0]++; }
static void trace_all(void) { tr_on = 1; for (int k = 0; k < 12; k++) for (int b = 0; b < 8; b++) { avr_irq_t *q = k == 8 ? 0 : avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('A' + k), b); if (q) avr_irq_register_notify(q, on_trace, &tr_n[k][b]); } }
static void note(const char *s) { if (tr_on) { fprintf(stderr, "until '%s':", s); for (int k = 0; k < 12; k++) for (int b = 0; b < 8; b++) { if (tr_n[k][b]) fprintf(stderr, " P%c%d=%ld", 'A' + k, b, tr_n[k][b]); tr_n[k][b] = 0; } fputc('\n', stderr); } ev_open("note"); ev_str("text", s); ev_end(); }
/* returns 0 at the end of the scenario */
static int live_step(void) {
  static char b[900]; printf("{\"t\": %.2f, \"halted\": %s, \"restarts\": %d, \"streaming\": %s, \"file_done\": %s, \"lines_done\": %d, \"motors_still_s\": %.1f, \"heaters\": {", now(), halted ? "true" : "false", restarts, st || st_held ? "true" : "false", st_done ? "true" : "false", st_acked, now() - last_step);
  for (int i = 0; i < nhe; i++) printf("%s\"%s\": %.1f", i ? ", " : "", he[i].name, he[i].T); printf("}, \"said\": \""); for (char *c = said; *c; c++) if (*c == '"') printf("'"); else putchar(*c); puts("\"}"); fflush(stdout); said[0] = 0; saidn = 0;
  if (!fgets(b, sizeof b, stdin)) return 0; b[strcspn(b, "\n")] = 0; free(op[0]); op[0] = strdup(b); nop = 1; cur = 0; op_t = -1; return 1;
}
static int scenario(void) {
  if (cur >= nop) return live ? live_step() : 0; char *o = op[cur]; double t = now(); int first = op_t < 0; if (first) op_t = t; double el = t - op_t;
  char w[24] = "", a[80] = ""; int n = 0; sscanf(o, "%23s %n", w, &n); char *rest = o + n; double x = 0, y = 0;
  if (!strcmp(w, "send")) { if (first) { if (halted) { note("not sent, the firmware has halted"); next(); return 1; } sscanf(rest, "%lf %n", &x, &n); okwait = 0; hsend(rest + n, 1); }
    else { sscanf(rest, "%lf", &x); if (ti >= tl && !okwait && !(s3g && q_busy)) next(); else if (halted) { okwait = 0; next(); } else if (el > x) { sscanf(rest, "%lf %n", &x, &n); fault("no-answer", rest + n); okwait = 0; next(); } } }
  else if (!strcmp(w, "pause")) { if (first) { ask108 = 0; okwait = 0; hsend("M25", 1); } else if (!okwait || ask108 || halted) next(); else if (el > 60) { fault("no-answer", "M25"); next(); } }
  else if (!strcmp(w, "resume")) { static int ph; /* a parked head first wants M108 and answers the old M25; then M24 lets the file go on */
    if (first) { if (ask108) { hsend("M108", 0); ph = 1; } else { okwait = 0; hsend("M24", 1); ph = 2; } }
    else if (halted || (ph == 2 && !okwait)) next(); else if (askpurge && t < askpurge_t + 1) ; else if (askpurge) { askpurge = 0; hsend("M876 S1", 0); /* the "Continue" button of its question */ } else if (ph == 1 && !okwait) { hsend("M24", 1); ph = 2; } else if (el > 120) { fault("no-answer", "resume"); next(); } }
  else if (!strcmp(w, "raw")) { hsend(rest, 0); next(); }
  else if (!strcmp(w, "sleep")) { if (el >= atof(rest)) next(); }
  else if (!strcmp(w, "waitfor")) { sscanf(rest, "%lf %n", &x, &n); if (first) { got = 0; snprintf(want, sizeof want, "%s", rest + n); } else if (got) next(); else if (halted) { want[0] = 0; next(); } else if (el > 300 && t - last_step > 300 && strstr(want, "Done printing")) { want[0] = 0; fault("print-stuck", "no motion for 300 s and no end of the print"); next(); } else if (el > x) { want[0] = 0; fault("never-said", rest + n); next(); } }
  else if (!strcmp(w, "link")) { if (link_open()) next(); else if (el > atof(rest)) { fault("no-usb-link", ""); next(); } }
  else if (!strcmp(w, "heat")) { sscanf(rest, "%79s %lf %lf", a, &x, &y); heater_t *h = &he[find_h(a)]; if (h->Ts >= x || halted) next(); else if (el > y) { fault("never-warm", a); next(); } }
  else if (!strcmp(w, "moving")) { if (first) { ax[0].seen = ax[0].nsteps + ax[1].nsteps; } else if (ax[0].nsteps + ax[1].nsteps > ax[0].seen + atoi(rest) || halted) next(); else if (el > 400) { fault("never-moved", ""); next(); } }
  else if (!strcmp(w, "extruded")) { double fed = 0; for (int i = 0; i < nax; i++) if (ax[i].name[0] == 'E') fed += ax[i].rmax - ax[i].mark / ax[i].spm; if (fed >= atof(rest) || halted) next(); else if (el > 900) { fault("never-extruded", ""); next(); } }
  else if (!strcmp(w, "idle")) { sscanf(rest, "%lf %lf", &x, &y); if ((el >= x && t - last_step >= x) || (halted && el > 1)) next(); else if (el > y) { fault("never-still", ""); next(); } }
  else if (!strcmp(w, "sensor")) { sscanf(rest, "%79s %lf", a, &x); char m[20] = ""; sscanf(rest, "%*s %19s", m); int h = find_h(a); he[h].mode = !strcmp(m, "ok") ? S_OK : !strcmp(m, "out") ? S_OUT : !strcmp(m, "open") ? S_OPEN : S_SHORT; char d[60]; sprintf(d, "sensor %s: %s", a, m); note(d); next(); }
  else if (!strcmp(w, "switch")) { char m[20] = ""; sscanf(rest, "%79s %19s", a, m); int k = -1; for (int i = 0; i < nsw; i++) if (!strcmp(sw[i].name, a)) k = i; if (k < 0) { fprintf(stderr, "no switch %s\n", a); exit(2); } sw[k].mode = !strcmp(m, "inverted") ? W_INVERTED : !strcmp(m, "dead") ? W_DEAD : !strcmp(m, "stuck") ? W_STUCK : W_NORMAL; char d[60]; sprintf(d, "switch %s: %s", a, m); note(d); switches(); next(); }
  else if (!strcmp(w, "card")) { sd_in = atoi(rest); drive(sd_det, sd_in ? sd_detlvl : !sd_detlvl); if (!sd_in) { sd_multi = sd_wr = sd_ready = sd_cn = 0; } note(sd_in ? "card in" : "card out"); next(); }
  else if (!strcmp(w, "card-switch")) { int in = atoi(rest); drive(sd_det, in ? sd_detlvl : !sd_detlvl); note(in ? "card switch says: card" : "card switch says: no card"); next(); } /* only the switch; the card itself stays */
  else if (!strcmp(w, "press")) { sscanf(rest, "%79s %lf", a, &x); if (first) { btn = P(a); drive(btn, 0); note("button pressed"); } else if (el > x) { drive(btn, 1); next(); } }
  else if (!strcmp(w, "touch")) { unsigned vp, val; sscanf(rest, "%i %i", (int *)&vp, (int *)&val); uint8_t k[9] = {0x5a, 0xa5, 6, 0x83, vp >> 8, vp & 255, 1, val >> 8, val & 255}; for (int j = 0; j < 9; j++) dwput(k[j]); note("screen touched"); next(); }
  else if (!strcmp(w, "page")) { sscanf(rest, "%lf %lf", &x, &y); if (dwpage == (int)x) next(); else if (el > y) { fault("screen-page-never-shown", rest); next(); } }
  else if (!strcmp(w, "mark")) { for (int i = 0; i < nax; i++) { ax[i].mark = ax[i].pos; ax[i].rmin = ax[i].rmax = axis_mm(&ax[i]); } note("mark"); next(); }
  else if (!strcmp(w, "limits")) { limits_on = atoi(rest); next(); }
  else if (!strcmp(w, "fork")) { /* start streaming, go on with the scenario */ if (*rest) snprintf(st_path, sizeof st_path, "%s", rest); st_done = st_sent = st_acked = 0; st = fopen(st_path, "r"); if (!st) { fprintf(stderr, "no gcode\n"); exit(2); } okwait = 0; next(); }
  else if (!strcmp(w, "streamed")) { if (st_done || halted) { if (halted && !st_done) { char d[80]; sprintf(d, "halted after %d of %d lines", st_acked, st_total); fault("print-stopped", d); if (st) { fclose(st); st = 0; } } next(); } else if (el > atof(rest)) { fault("print-never-ended", ""); next(); } }
  else if (!strcmp(w, "hold")) { if (atoi(rest)) { st_held = st; st = 0; } else { st = st_held; st_held = 0; } note(atoi(rest) ? "host pauses" : "host goes on"); next(); }
  else if (!strcmp(w, "drop")) { if (st) fclose(st); if (st_held) fclose(st_held); st = st_held = 0; okwait = 0; note("host stops the print"); next(); }
  else if (!strcmp(w, "note")) { note(rest); next(); }
  else { fprintf(stderr, "unknown step: %s\n", o); exit(2); }
  return 1;
}
static void stream(void) {
  static char b[400]; if (!st || ti < tl || halted) return; if (okwait > 0) return; if (st_sent > st_acked) st_acked = st_sent;
  while (fgets(b, sizeof b, st)) { char *c = strchr(b, ';'); if (c) *c = 0; int n = strlen(b); while (n && (b[n - 1] == '\n' || b[n - 1] == '\r' || b[n - 1] == ' ')) b[--n] = 0; if (!n) continue; hsend(b, 1); st_sent++; return; }
  fclose(st); st = 0; st_done = 1; note("file sent");
}

/* ---------- set up ---------- */
static uint8_t *fw; static uint32_t fsz, fst; static uint8_t *ee; static int eesz; static char cfg_sd[600];
static void setup(FILE *f) {
  static char b[9000]; char k[32]; int n; static char dwpin; (void)dwpin;
  while (fgets(b, sizeof b, f)) { b[strcspn(b, "\n")] = 0; if (sscanf(b, "%31s %n", k, &n) < 1) continue; char *r = b + n, s[8][80]; memset(s, 0, sizeof s); double d[12] = {0};
    if (!strcmp(k, "mcu")) { sscanf(r, "%79s %lf", s[0], &hz); avr = avr_make_mcu_by_name(s[0]); if (!avr) { fprintf(stderr, "unknown processor %s\n", s[0]); exit(2); } avr_init(avr); avr->frequency = hz; avr->vcc = avr->avcc = avr->aref = 5000; avr->log = LOG_ERROR; avr->run_cycle_limit = 400; }
    else if (!strcmp(k, "flash")) { fw = read_ihex_file(r, &fsz, &fst); if (!fw || fst + fsz > avr->flashend + 1) { fprintf(stderr, "cannot load %s (%u bytes at %u)\n", r, fsz, fst); exit(2); } memcpy(avr->flash + fst, fw, fsz); avr->codeend = avr->flashend; avr->pc = 0; }
    else if (!strcmp(k, "eeprom")) { FILE *e = fopen(r, "rb"); if (!e) { fprintf(stderr, "no eeprom file\n"); exit(2); } ee = malloc(65536); eesz = fread(ee, 1, 65536, e); fclose(e); avr_eeprom_desc_t q = {ee, 0, eesz}; avr_ioctl(avr, AVR_IOCTL_EEPROM_SET, &q); }
    else if (!strcmp(k, "limit")) limit = atof(r);
    else if (!strcmp(k, "axis")) { axis_t *a = &ax[nax++]; double p0; sscanf(r, "%7s %lf %lf %lf %lf %d", a->name, &a->spm, &a->lo, &a->hi, &p0, &a->limited); a->pos = a->mark = lround(p0 * a->spm); a->plo = lround(a->lo * a->spm); a->phi = lround(a->hi * a->spm); a->rmin = a->rmax = p0; }
    else if (!strcmp(k, "bed")) { sscanf(r, "%lf %lf %lf %lf %lf", &bd.x0, &bd.x1, &bd.y0, &bd.y1, &bd.tol); bd.on = 1; }
    else if (!strcmp(k, "motor")) { motor_t *m = &mo[nmo]; sscanf(r, "%7s %79s %79s %79s %d %d", s[0], s[1], s[2], s[3], &m->neg, &m->act); for (int i = 0; i < nax; i++) if (!strcmp(ax[i].name, s[0])) m->axis = i; strcpy(m->name, s[0]); m->ps = P(s[1]); m->pd = P(s[2]); m->pe = P(s[3]); m->on = m->pe.port ? 0 : 1;
      avr_irq_register_notify(irq(m->ps), on_step, (void *)(long)nmo); avr_irq_register_notify(irq(m->pd), on_dir, (void *)(long)nmo); if (m->pe.port) { m->on = 0; avr_irq_register_notify(irq(m->pe), on_en, (void *)(long)nmo); } nmo++; }
    else if (!strcmp(k, "switch")) { switch_t *w = &sw[nsw]; sscanf(r, "%15s %79s %79s %d %lf %d %d %lf %lf %lf %lf", w->name, s[1], s[0], &w->side, &w->at, &w->level_closed, &w->probe, &w->ox, &w->oy, &w->bx, &w->by); for (int i = 0; i < nax; i++) if (!strcmp(ax[i].name, s[0])) w->axis = i; swp[nsw] = P(s[1]); if (!w->probe) ground(swp[nsw]); w->closed = -1; nsw++; }
    else if (!strcmp(k, "heater")) { heater_t *h = &he[nhe]; sscanf(r, "%23s %79s %d %79s %d %lf %lf %lf %lf %lf %lf %d %d %23s", h->name, s[0], &ho[nhe].act, s[1], &hadc[nhe], &h->P, &h->C, &h->H, &h->Hfan, &h->R, &h->amb, &h->mv_open, &h->mv_short, hfan[nhe]); h->T = h->Ts = h->maxT = h->maxTs = h->amb; ho[nhe].p = P(s[0]); ho[nhe].lvl = !ho[nhe].act; out_pwm(&ho[nhe], s[1]); avr_irq_register_notify(irq(ho[nhe].p), on_out, &ho[nhe]); hshow[nhe] = -1e9; nhe++; }
    else if (!strcmp(k, "table")) { heater_t *h = &he[nhe - 1]; char *q = r; h->tab0 = strtol(q, &q, 10); while (h->ntab < 640) { char *e; double v = strtod(q, &e); if (e == q) break; h->tab[h->ntab++] = v; q = e; } }
    else if (!strcmp(k, "fan")) { sscanf(r, "%23s %79s %d %79s", fa[nfa].name, s[0], &fo[nfa].act, s[1]); fo[nfa].p = P(s[0]); fo[nfa].lvl = !fo[nfa].act; out_pwm(&fo[nfa], s[1]); avr_irq_register_notify(irq(fo[nfa].p), on_out, &fo[nfa]); nfa++; }
    else if (!strcmp(k, "uart")) { sscanf(r, "%d %lf", &uart, &baud); bytetime = 10.5 / baud; uint32_t z = 0; for (char u = '0'; u <= '3'; u++) avr_ioctl(avr, AVR_IOCTL_UART_SET_FLAGS(u), &z); u_in = avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0' + uart), UART_IRQ_INPUT); avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0' + uart), UART_IRQ_OUTPUT), on_uart, 0); }
    else if (!strcmp(k, "s3g")) s3g = 1;
    else if (!strcmp(k, "trace")) trace_all();
    else if (!strcmp(k, "live")) live = 1;
    else if (!strcmp(k, "i2c")) { int a; sscanf(r, "%i", &a); i2c_add(a); }
    else if (!strcmp(k, "ads1118")) { sscanf(r, "%79s %79s %79s %79s %d %d %lf", s[0], s[1], s[2], s[3], &ad.h[0], &ad.h[1], &ad.amb_mv); ad.cs = P(s[0]); ad.sck = P(s[1]); ad.mosi = P(s[2]); ad.miso = P(s[3]); ad.on = 1; ad.cfg = 0x058B; for (long i = 0; i < 3; i++) avr_irq_register_notify(irq(P(s[i])), on_ad, (void *)i); ad_new(); }
    else if (!strcmp(k, "hd44780-shift")) { scr = 2; memset(hd, ' ', sizeof hd); sscanf(r, "%79s %79s %79s", s[0], s[1], s[2]); for (long i = 0; i < 3; i++) avr_irq_register_notify(irq(P(s[i])), on_sr, (void *)i); }
    else if (!strcmp(k, "usb")) { usb = 1; avr_irq_t *i = avr_io_getirq(avr, AVR_IOCTL_USB_GETIRQ(), USB_IRQ_ATTACH); if (!i) { fprintf(stderr, "this processor has no USB\n"); exit(2); } avr_irq_register_notify(i, on_attach, 0); avr_ioctl(avr, AVR_IOCTL_USB_VBUS, (void *)1); }
    else if (!strcmp(k, "dwin")) { int u = atoi(r); dw_in = avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0' + u), UART_IRQ_INPUT); avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0' + u), UART_IRQ_OUTPUT), on_dwin, 0); }
    else if (!strcmp(k, "st7920") || !strcmp(k, "hd44780")) { scr = k[0] == 's' ? 1 : 2; memset(hd, ' ', sizeof hd); int c = sscanf(r, "%79s %79s %79s %79s %79s %79s", s[0], s[1], s[2], s[3], s[4], s[5]); for (long i = 0; i < c; i++) avr_irq_register_notify(irq(P(s[i])), on_lcd, (void *)i); }
    else if (!strcmp(k, "sd")) { sscanf(r, "%79s %79s %d %d %599s", s[0], s[1], &sd_detlvl, &sd_in, cfg_sd); sd_img = fopen(cfg_sd, "r+b"); if (!sd_img) { fprintf(stderr, "no card image\n"); exit(2); } fseek(sd_img, 0, SEEK_END); sd_nblk = ftell(sd_img) / 512; sd_seen = calloc(sd_nblk, 1); sd_det = P(s[1]);
      avr_irq_register_notify(irq(P(s[0])), on_cs, 0); spi_in = avr_io_getirq(avr, AVR_IOCTL_SPI_GETIRQ(0), SPI_IRQ_INPUT); avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_SPI_GETIRQ(0), SPI_IRQ_OUTPUT), on_spi, 0); if (sd_det.port) drive(sd_det, sd_in ? sd_detlvl : !sd_detlvl); }
    else if (!strcmp(k, "bltouch")) { sscanf(r, "%79s", s[0]); bl.sw = nsw - 1; avr_irq_register_notify(irq(P(s[0])), on_servo, 0); }
    else if (!strcmp(k, "analog")) { int ch, mv; sscanf(r, "%d %d", &ch, &mv); avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_ADC0 + ch), mv); }
    else if (!strcmp(k, "wire")) { sscanf(r, "%79s %lf", s[0], &d[0]); drive(P(s[0]), (int)d[0]); }
    else if (!strcmp(k, "gcode")) { sscanf(r, "%d %599s", &st_total, st_path); }
    else if (!strcmp(k, "do")) op[nop++] = strdup(r);
    else { fprintf(stderr, "unknown setting %s\n", k); exit(2); }
  }
}
int main(int c, char **v) {
  if (c < 4) return 2; FILE *f = fopen(v[1], "r"); ev = fopen(v[2], "w"); if (!f || !ev) return 2; setvbuf(ev, 0, _IOFBF, 1 << 16); setup(f); fclose(f); switches(); last_step = 0;
  avr_cycle_count_t nphys = 0, ntick = 0, nview = 0, nslow = 0, dphys = DT * hz, dtick = 100e-6 * hz, dview = 0.1 * hz; int dead = 0, run = 1; char why[24] = "scenario-end"; long shown[MAXA]; for (int i = 0; i < nax; i++) shown[i] = 1L << 60;
  while (run) {
    if (!dead) { avr_cycle_count_t was = avr->cycle; int s = avr_run(avr); if (avr->cycle < was) { before += was; nphys = ntick = nview = nslow = 0; ti = tl = okwait = 0; dwl = 0; redrive(); restarts++; fault("firmware-restarted", "the watchdog reset the processor"); } if (s == cpu_Done || s == cpu_Crashed) { dead = 1; halted = 1; fault(s == cpu_Done ? "firmware-stopped-itself" : "cpu-crashed", ""); } } else avr->cycle += dtick;
    if (avr->cycle < ntick) continue; ntick = avr->cycle + dtick; double t = now();
    if (usb) usb_poll(); else if (ti < tl && t >= tnext) { avr_raise_irq(u_in, (uint8_t)tx[ti++]); tnext = t + bytetime; }
    if (dw_in && dwh != dwt && t >= dwnext) { avr_raise_irq(dw_in, dwq[dwh++ & 255]); dwnext = t + 200e-6; }
    if (bl.sw >= 0) switches(); ad_tick(); if (s3g) s3tick();
    stream(); run = scenario(); if (t > limit) { fault("time-limit", cur < nop ? op[cur] : ""); strcpy(why, "time-limit"); run = 0; }
    if (avr->cycle >= nphys) { static double tl_; double dt = t - tl_; tl_ = t; nphys = avr->cycle + dphys; if (dt <= 0) dt = DT;
      for (int i = 0; i < nfa; i++) { double q = out_duty(&fo[i], dt); fa[i].duty += (q - fa[i].duty) * 0.2; }
      for (int i = 0; i < nhe; i++) { double q = out_duty(&ho[i], dt), fd = 0; for (int j = 0; j < nfa; j++) if (!strcmp(fa[j].name, hfan[i])) fd = fa[j].duty; heater_step(&he[i], q, fd, dt); hduty[i] += q * dt; if (hadc[i] >= 0) avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_ADC0 + hadc[i]), (uint32_t)(sensor_mv(&he[i]) + 0.5)); } }
    if (avr->cycle >= nview) { nview = avr->cycle + dview; for (int i = 0; i < nax; i++) if (ax[i].pos != shown[i]) { shown[i] = ax[i].pos; ev_open("axis"); ev_str("axis", ax[i].name); ev_f(", \"pos\": %.3f", axis_mm(&ax[i])); ev_end(); } }
    if (avr->cycle >= nslow) { static double ls; double w = t - ls; ls = t; nslow = avr->cycle + (avr_cycle_count_t)hz; if (scr) show();
      for (int i = 0; i < nhe; i++) { double p = w > 0 ? hduty[i] / w : 0; hduty[i] = 0; if (p > 0.001 || fabs(he[i].T - hshow[i]) > 0.5) { hshow[i] = p > 0.001 ? -1e9 : he[i].T; ev_open("heater"); ev_str("name", he[i].name); ev_f(", \"temp\": %.2f, \"sensor\": %.2f, \"power\": %.3f", he[i].T, he[i].mode == S_OUT ? he[i].amb : he[i].Ts, p); ev_end(); } }
      for (int i = 0; i < nfa; i++) if (fabs(fa[i].duty - fa[i].shown) > 0.02) { fa[i].shown = fa[i].duty; ev_open("fan"); ev_str("name", fa[i].name); ev_f(", \"duty\": %.2f", fa[i].duty); ev_end(); } }
  }
  for (int i = 0; i < nax; i++) if (ax[i].pos != shown[i]) { ev_open("axis"); ev_str("axis", ax[i].name); ev_f(", \"pos\": %.3f", axis_mm(&ax[i])); ev_end(); }
  if (scr) show(); ev_open("end"); ev_str("reason", why); ev_end(); fclose(ev);
  FILE *o = fopen(v[3], "w"); fprintf(o, "{\"t\": %.3f, \"reason\": \"%s\", \"halted\": %s, \"restarts\": %d, \"cpu_stopped\": %s, \"faults\": %d, \"serial_lines\": %d, \"lowest_over_bed\": %.4f,\n \"sent\": %d, \"acked\": %d, \"file_sent\": %s, \"sd_reads\": %lu, \"sd_writes\": %lu,\n \"axes\": {", now(), why, halted ? "true" : "false", restarts, dead ? "true" : "false", nfault, lines_in, bd.low, st_sent, st_acked, st_done ? "true" : "false", sd_reads, sd_writes);
  for (int i = 0; i < nax; i++) fprintf(o, "%s\"%s\": {\"pos\": %.4f, \"from_mark_mm\": %.4f, \"from_mark_steps\": %ld, \"min\": %.4f, \"max\": %.4f, \"steps\": %ld, \"lost_steps\": %ld, \"steps_while_off\": %ld}", i ? ",\n  " : "", ax[i].name, axis_mm(&ax[i]), (ax[i].pos - ax[i].mark) / ax[i].spm, ax[i].pos - ax[i].mark, ax[i].rmin, ax[i].rmax, ax[i].nsteps, ax[i].lost, ax[i].offsteps);
  fprintf(o, "},\n \"motors\": {"); for (int i = 0; i < nmo; i++) fprintf(o, "%s\"%s\": %s", i ? ", " : "", mo[i].name, mo[i].on ? "true" : "false");
  fprintf(o, "},\n \"heaters\": {"); for (int i = 0; i < nhe; i++) fprintf(o, "%s\"%s\": {\"temp\": %.2f, \"sensor\": %.2f, \"max_temp\": %.2f, \"max_sensor\": %.2f, \"joule\": %.0f, \"on\": %s}", i ? ", " : "", he[i].name, he[i].T, he[i].Ts, he[i].maxT, he[i].maxTs, he[i].joule, "null");
  fprintf(o, "},\n \"fans\": {"); for (int i = 0; i < nfa; i++) fprintf(o, "%s\"%s\": %.3f", i ? ", " : "", fa[i].name, fa[i].duty);
  fprintf(o, "},\n \"sd_blocks\": ["); int k = 0; for (uint32_t i = 0; i < sd_nblk; i++) if (sd_seen && sd_seen[i]) fprintf(o, "%s%u", k++ ? "," : "", i); fprintf(o, "]}\n"); fclose(o);
  if (c > 4) { static uint8_t q[65536]; static const int z[3] = {4096, 2048, 1024}; for (int i = 0; i < 3; i++) { avr_eeprom_desc_t d = {q, 0, z[i]}; if (avr_ioctl(avr, AVR_IOCTL_EEPROM_GET, &d) == 0) { FILE *x = fopen(v[4], "wb"); fwrite(q, 1, z[i], x); fclose(x); break; } } }
  if (ee) free(ee); return 0;
}
