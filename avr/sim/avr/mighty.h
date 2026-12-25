/* mighty.h - what a MakerBot MightyBoard has and the other boards do not:
   the ADS1118 thermocouple chip, the character screen behind a shift register, and a host that speaks MakerBot's binary "s3g" language.
   Sources: TI's ADS1118 data sheet; the public Sailfish source (Packet.cc, Host.cc, Command.cc, StandardLiquidCrystalSerial.cc). */

/* ---------- ADS1118: two thermocouples and its own temperature ---------- */
static struct { int on, h[2], busy, n, mosi_v; pin_t cs, sck, mosi, miso; uint32_t in, out; uint16_t cfg; double ready, amb_mv; } ad;
static uint16_t ad_value(void) {
  if (ad.cfg & 0x10) return (uint16_t)((int)(he[0].amb / 0.03125) << 2);
  int m = ad.cfg >> 12 & 7, k = m == 0 ? ad.h[0] : m == 3 ? ad.h[1] : -1; if (k < 0) return 0x7fff; /* nothing plugged in: full scale */
  double mv = sensor_mv(&he[k]); if (mv > 100) return 0x7fff; return (uint16_t)(int)lround((mv - ad.amb_mv) / 0.0078125);
}
static void ad_new(void) { static const int r[8] = {8, 16, 32, 64, 128, 250, 475, 860}; ad.busy = 1; ad.n = 0; ad.ready = now() + 1.0 / r[ad.cfg >> 5 & 7]; drive(ad.miso, 1); }
static void ad_tick(void) { if (ad.on && ad.busy && ad.n == 0 && now() >= ad.ready) { ad.busy = 0; drive(ad.miso, 0); } }
static void on_ad(avr_irq_t *i, uint32_t v, void *p) {
  int b = v & 1; static int cs, sck; long k = (long)p;
  if (k == 0) { if (b && !cs && ad.n >= 16) ad_new(); if (b) ad.n = 0; cs = b; return; } if (k == 2) { ad.mosi_v = b; return; }
  if (b == sck) return; sck = b; if (cs) return;
  if (b) { if (ad.n == 0) ad.out = (uint32_t)ad_value() << 16 | ad.cfg; drive(ad.miso, ad.out >> (31 - ad.n) & 1); }
  else { ad.in = ad.in << 1 | ad.mosi_v; if (++ad.n == 16 && (ad.in & 6) == 2) ad.cfg = ad.in; if (ad.n == 32) ad_new(); }
}

/* ---------- I2C chips that only take orders (the LED driver): every byte is acknowledged, nothing is done with it ---------- */
static uint8_t i2c_has[128]; static int i2c_sel; static avr_irq_t *i2c_in;
static void on_i2c(avr_irq_t *i, uint32_t v, void *p) {
  avr_twi_msg_irq_t m; m.u.v = v; int a = m.u.twi.addr >> 1;
  if (m.u.twi.msg & TWI_COND_STOP) i2c_sel = 0;
  if (m.u.twi.msg & TWI_COND_START) i2c_sel = i2c_has[a & 127];
  if (i2c_sel && m.u.twi.msg & (TWI_COND_START | TWI_COND_WRITE)) avr_raise_irq(i2c_in, avr_twi_irq_msg(TWI_COND_ACK, m.u.twi.addr, 1));
}
static void i2c_add(int a) { i2c_has[a & 127] = 1; if (i2c_in) return; i2c_in = avr_io_getirq(avr, AVR_IOCTL_TWI_GETIRQ(0), TWI_IRQ_INPUT); avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_TWI_GETIRQ(0), TWI_IRQ_OUTPUT), on_i2c, 0); }

/* ---------- character screen behind an 8-bit shift register ---------- */
static void on_sr(avr_irq_t *i, uint32_t v, void *p) {
  static int d, c, s; static uint8_t reg; int b = v & 1; long k = (long)p;
  if (k == 0) { if (b && !s) { hd_rs = reg >> 1 & 1; for (int j = 0; j < 4; j++) hd_d[j] = reg >> (4 + j) & 1; int e = reg >> 3 & 1; if (!e && hd_en) hd_fall(); hd_en = e; } s = b; }
  else if (k == 1) { if (b && !c) reg = reg << 1 | d; c = b; } else d = b;
}

/* ---------- s3g host. The scenario still says M105, G28, M24 ...; here they become s3g packets, and the answers become the usual text ---------- */
enum { Q_OK, Q_TEMP, Q_POS, Q_FIN, Q_VER, Q_DIR, Q_PLAY, Q_STATS, Q_MOVE };
static struct { uint8_t b[64]; int n; } pq[16]; static int pqn, pqi, q_kind, q_busy, q_quiet, q_play, q_tries; static double q_t, q_next, q_poll; static int32_t q_r[8]; static double q_at[3]; static int q_known; /* where the last G1 goes */ static char q_line[100]; static int q_bed; static char q_file[40] = "t.x3g";
static uint8_t rp[80]; static int rpn;
static int crc8(int c, int b) { c ^= b; for (int i = 0; i < 8; i++) c = c & 1 ? c >> 1 ^ 0x8c : c >> 1; return c; }
static void q_add(int n, ...) { va_list a; va_start(a, n); pq[pqn].n = n; for (int i = 0; i < n; i++) pq[pqn].b[i] = va_arg(a, int); va_end(a); pqn++; }
static void q_32(int32_t v) { uint8_t *b = pq[pqn - 1].b; int *n = &pq[pqn - 1].n; for (int i = 0; i < 4; i++) b[(*n)++] = v >> (8 * i); }
static void q_out(void) { if (ti >= tl) ti = tl = 0; uint8_t *b = pq[pqi].b; int n = pq[pqi].n, c = 0; tx[tl++] = (char)0xD5; tx[tl++] = n; for (int i = 0; i < n; i++) { tx[tl++] = b[i]; c = crc8(c, b[i]); } tx[tl++] = c; q_t = now(); q_next = 0; rpn = 0; }
static void q_text(const char *f, ...) { va_list a; va_start(a, f); ln = vsnprintf(line, 600, f, a); va_end(a); rxline(); }
static double word(const char *s, char k, double no) { for (const char *c = s + 1; *c; c++) if (*c == k && c[-1] == ' ') return atof(c + 1); return no; }
static void q_start(int kind, int quiet) { q_kind = kind; q_quiet = quiet; q_busy = 1; pqi = 0; q_tries = 0; if (pqn) q_out(); else { q_busy = 0; q_text("ok"); } }
static void s3send(const char *s) {
  char c = s[0]; int n = atoi(s + 1), kind = Q_OK; pqn = 0; snprintf(q_line, sizeof q_line, "%s", s);
  if (c == 'M' && n == 105) { q_add(3, 10, 0, 2); q_add(3, 10, 0, 32); q_add(3, 10, 0, 30); q_add(3, 10, 0, 33); q_add(3, 10, 1, 2); q_add(3, 10, 1, 32); kind = Q_TEMP; }
  else if (c == 'M' && n == 114) { q_add(1, 21); kind = Q_POS; }
  else if (c == 'M' && n == 115) { q_add(3, 27, 100, 0); kind = Q_VER; }
  else if (c == 'M' && n == 400) { q_add(1, 11); kind = Q_FIN; }
  else if (c == 'M' && n == 20) { q_add(2, 18, 1); kind = Q_DIR; }
  else if (c == 'M' && (n == 104 || n == 109)) { int t = word(s, 'S', 0); int k = word(s, 'T', 0); q_add(6, 136, k, 3, 2, t & 255, t >> 8); if (n == 109) { q_add(6, 135, k, 100, 0, 88, 2); q_add(1, 11); kind = Q_FIN; } }
  else if (c == 'M' && n == 140) { int t = word(s, 'S', 0); q_add(6, 136, 0, 31, 2, t & 255, t >> 8); }
  else if (c == 'M' && n == 84) q_add(2, 137, 0x1f);
  else if (c == 'M' && n == 25) q_add(1, 8);
  else if (c == 'M' && n == 24 && q_play) q_add(1, 8);
  else if (c == 'M' && n == 24) { q_add(1, 16); for (char *f = q_file; ; f++) { pq[0].b[pq[0].n++] = *f; if (!*f) break; } kind = Q_PLAY; q_play = 1; }
  else if (c == 'G' && n == 28) { q_known = 0; int x = !!strchr(s + 1, 'X'), y = !!strchr(s + 1, 'Y'), z = !!strchr(s + 1, 'Z'), all = !(x | y | z), f = (all ? 3 : x | y << 1), g = f | (all || z ? 4 : 0); /* X and Y to the far end, Z to the nozzle, then the stored home place: what the machine's normal start code does */
    if (f) { int us = 1e6 / (2500 / 60. * ax[0].spm); q_add(8, 132, f, us & 255, us >> 8, 0, 0, 20, 0); } if (g & 4) { int us = 1e6 / (1100 / 60. * ax[2].spm); q_add(8, 131, 4, us & 255, us >> 8, 0, 0, 20, 0); } q_add(2, 144, g); q_add(1, 11); kind = Q_FIN; }
  else if (c == 'G' && (n == 1 || n == 0)) { q_add(1, 21); kind = Q_MOVE; }
  q_start(kind, 0);
}
static int32_t r32(int i) { return (int32_t)((uint32_t)rp[i] | rp[i + 1] << 8 | rp[i + 2] << 16 | (uint32_t)rp[i + 3] << 24); }
static void q_reply(void) { /* rp: the payload; rp[0] the answer code */
  int code = rp[0], n = rpn - 3, last; q_tries = 0;
  if (code == 0x82) { q_next = now() + 0.05; return; } /* its buffer is full: again in a moment */
  if (code != 0x81) { const char *w = code == 0x89 ? "print cancelled" : code == 0x8b ? "heater failure, stopped" : code == 0x8a ? "busy printing" : code == 0x85 ? "unknown command" : "not accepted"; q_busy = 0;
    if (code == 0x89 || code == 0x8b) { q_text("Error: s3g answer 0x%02X, %s", code, w); } if (!q_quiet) q_text("ok (s3g answer 0x%02X, %s)", code, w); return; }
  if (q_kind == Q_TEMP) q_r[pqi] = (int16_t)(rp[1] | rp[2] << 8);
  if (q_kind == Q_FIN && pqi == pqn - 1 && !rp[1]) { q_next = now() + 0.1; return; }
  if (q_kind == Q_DIR && n > 2 && rp[2]) { rp[rpn - 1] = 0; q_text("%s", (char *)rp + 2); pq[0].b[1] = 0; q_next = now() + 0.01; return; }
  if (q_kind == Q_MOVE && pqi == 0) { int32_t p[3]; double d = 0; for (int i = 0; i < 3; i++) { double at = q_known ? q_at[i] : r32(1 + 4 * i) / ax[i].spm, to = word(q_line, "XYZ"[i], at); q_at[i] = to; p[i] = lround(to * ax[i].spm); d += (to - at) * (to - at); }
    q_known = 1; pqn = 1; q_add(1, 142); for (int i = 0; i < 3; i++) q_32(p[i]); q_32(0); q_32(0); q_32(sqrt(d) / (word(q_line, 'F', 1500) / 60) * 1e6 + 1); pq[1].b[pq[1].n++] = 0x18; }
  last = ++pqi >= pqn; if (!last) { q_out(); return; } q_busy = 0;
  if (q_kind == Q_TEMP) { if (nhe > 2) q_text("ok T0:%d.0 /%d.0 B:%d.0 /%d.0 T1:%d.0 /%d.0", q_r[0], q_r[1], q_r[2], q_r[3], q_r[4], q_r[5]); else q_text("ok T:%d.0 /%d.0", q_r[0], q_r[1]); }
  else if (q_kind == Q_POS) { q_text("X:%.2f Y:%.2f Z:%.2f E:%.2f Count X:%d Y:%d Z:%d", r32(1) / ax[0].spm, r32(5) / ax[1].spm, r32(9) / ax[2].spm, -r32(13) / ax[3].spm, r32(1), r32(5), r32(9)); q_text("ok"); }
  else if (q_kind == Q_VER) q_text("ok FIRMWARE version %d.%d, variant 0x%02X", (rp[1] | rp[2] << 8) / 100, (rp[1] | rp[2] << 8) % 100, rp[5]);
  else if (q_kind == Q_PLAY) { if (rp[1]) q_text("Error: the card file cannot be played, code %d", rp[1]); q_text("ok"); }
  else if (q_kind == Q_STATS) { if (rp[1] == 2) q_text("Done printing file (build state 2, %d min)", rp[3]); else if (rp[1] == 4) q_text("Error: print cancelled (build state 4)"); if (rp[1] == 2 || rp[1] == 4) q_play = 0; }
  else q_text("ok");
}
static void s3byte(uint8_t v) {
  if (rpn == 0) { if (v == 0xD5) { rp[0] = v; rpn = 1; } return; } if (rpn >= 79) { rpn = 0; return; } rp[rpn++] = v;
  if (rpn >= 2 && rpn == rp[1] + 3) { int c = 0, n = rp[1]; for (int i = 0; i < n; i++) c = crc8(c, rp[2 + i]); if (c != v) { fault("s3g-bad-checksum", ""); rpn = 0; return; } memmove(rp, rp + 2, n); if (q_busy && !q_next) q_reply(); rpn = 0; }
}
static void s3tick(void) {
  double t = now(); if (q_busy) { if (q_next && t >= q_next) q_out(); else if (!q_next && t - q_t > 1.0 && ti >= tl) { if (++q_tries > 5) { q_tries = 0; q_busy = 0; if (!halted) fault("no-answer", q_line); } else q_out(); } return; }
  if (want[0] && q_play && t >= q_poll) { q_poll = t + 1; pqn = 0; q_add(1, 24); q_start(Q_STATS, 1); }
}
