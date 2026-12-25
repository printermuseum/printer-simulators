// STM32F446 (reference manual RM0390): clocks, GPIO, ADC1/ADC3, SPI1-4, timers as PWM, USB OTG full speed in device mode, watchdog.
#include <string.h>
#include <stddef.h>
#include <stdlib.h>
#include "board.h"
typedef struct { u32 sts; u8 d[64]; } Rx;
typedef struct { u32 ctl, intr, tsiz; u8 f[128]; int n; } In;
typedef struct { u32 ctl, intr, tsiz; } Out;
typedef struct { u32 sr, cr1, cr2, smpr[2], sqr[3], dr; u64 done; } Adc;
typedef struct { u32 cr1, cr2; int dr; bool rx; u64 ready; } Spi;
typedef struct {
    u32 rcc[38], acr, pwr[2], gpio[8][10], bkp[20], ccr; Adc adc[3]; Spi spi[4];
    u32 g[80], d[16]; In in[6]; Out out[6]; Rx q[16]; int qh, qn, rdpos; u8 cur[64];
    u32 iwdg_pr, iwdg_rlr; bool iwdg_on; u32 tim[15][20];       // TIM1..TIM14
    u8 flash[512 * 1024], ram[128 * 1024], uid[12];
} F4;
enum { MODER, OTYPER, OSPEEDR, PUPDR, IDR, ODR, BSRR, LCKR, AFRL, AFRH };

/* timers as PWM: which pin and alternate function belongs to which timer channel (the pins Klipper's hard_pwm.c knows) */
#define PA(n) (n)
#define PB(n) (16 + (n))
#define PC(n) (32 + (n))
#define PD(n) (48 + (n))
#define PE(n) (64 + (n))
#define PF(n) (80 + (n))
static const struct { u8 t, pin, ch, af; } tpin[] = {
    { 2, PB(2), 4, 1 }, { 8, PC(6), 1, 3 }, { 8, PC(7), 2, 3 }, { 8, PC(8), 3, 3 }, { 8, PC(9), 4, 3 }, { 11, PF(7), 1, 3 }, { 12, PB(14), 1, 9 }, { 12, PB(15), 2, 9 },
    { 13, PA(6), 1, 9 }, { 13, PF(8), 1, 9 }, { 14, PA(7), 1, 9 }, { 14, PF(9), 1, 9 }, { 1, PA(8), 1, 1 }, { 1, PE(9), 1, 1 }, { 1, PA(9), 2, 1 }, { 1, PE(11), 2, 1 },
    { 1, PA(10), 3, 1 }, { 1, PE(13), 3, 1 }, { 1, PA(11), 4, 1 }, { 1, PE(14), 4, 1 }, { 2, PA(5), 1, 1 }, { 2, PA(15), 1, 1 }, { 2, PB(3), 2, 1 }, { 2, PB(10), 3, 1 }, { 2, PB(11), 4, 1 },
    { 3, PB(4), 1, 2 }, { 3, PB(5), 2, 2 }, { 3, PB(0), 3, 2 }, { 3, PB(1), 4, 2 }, { 4, PB(6), 1, 2 }, { 4, PD(12), 1, 2 }, { 4, PB(7), 2, 2 }, { 4, PD(13), 2, 2 }, { 4, PD(14), 3, 2 }, { 4, PD(15), 4, 2 },
    { 5, PA(0), 1, 2 }, { 5, PA(1), 2, 2 }, { 5, PA(2), 3, 2 }, { 5, PA(3), 4, 2 }, { 9, PE(5), 1, 3 }, { 9, PE(6), 2, 3 }, { 10, PB(8), 1, 3 }, { 11, PB(9), 1, 3 } };
static int tpin_of(F4 *s, int pin) {
    int p = pin >> 4, n = pin & 15; u32 af = s->gpio[p][n < 8 ? AFRL : AFRH] >> 4 * (n & 7) & 15;
    for (unsigned i = 0; i < sizeof tpin / sizeof *tpin; i++) if (tpin[i].pin == pin && tpin[i].af == af) return i;
    return -1;
}
static int tim_of(u32 a) {      // address -> timer number
    if (a >= 0x40000000 && a < 0x40002400) { static const u8 k[9] = { 2, 3, 4, 5, 0, 0, 12, 13, 14 }; return k[(a - 0x40000000) >> 10]; }
    if (a >= 0x40010000 && a < 0x40010800) return a & 0x400 ? 8 : 1;
    if (a >= 0x40014000 && a < 0x40014c00) return 9 + ((a - 0x40014000) >> 10);
    return 0;
}
static void tim_update(MCU *m, int t) {
    F4 *s = m->p; u32 *r = s->tim[t];
    for (unsigned i = 0; i < sizeof tpin / sizeof *tpin; i++) if (tpin[i].t == t) {
        int pin = tpin[i].pin, ch = tpin[i].ch - 1; if (m->pin[pin].mode != 2 || tpin_of(s, pin) != (int)i) continue;
        if (!(r[8] >> 4 * ch & 1) || !(r[0] & 1) || ((t == 1 || t == 8) && !(r[17] >> 15 & 1))) continue;       // channel, counter, main output
        if ((r[6 + ch / 2] >> (ch & 1 ? 12 : 4) & 7) != 6 || r[8] >> (4 * ch + 1) & 1) { cpu_halt(&m->c, "TIM%d channel %d: only PWM mode 1, active high, is modelled", t, ch + 1); return; }
        double d = r[13 + ch] / (r[11] + 1.0); pin_duty(m, pin, d > 1 ? 1 : d);
    }
}
static void pin_cfg(MCU *m, int p, int n) {
    F4 *s = m->p; Pin *q = &m->pin[p * 16 + n]; u32 *r = s->gpio[p]; int md = r[MODER] >> 2 * n & 3, pu = r[PUPDR] >> 2 * n & 3;
    q->pull = pu == 1 ? 1 : pu == 2 ? -1 : 0; q->out = r[ODR] >> n & 1; q->oe = md == 1 && !(r[OTYPER] >> n & 1 && q->out); q->mode = md == 3 ? 1 : md == 2 ? (tpin_of(s, p * 16 + n) >= 0 ? 2 : 3) : 0; pin_update(m, p * 16 + n);
}
static void odr_set(MCU *m, int p, u32 v) { F4 *s = m->p; u32 d = (s->gpio[p][ODR] ^ v) & 0xffff; s->gpio[p][ODR] = v & 0xffff; while (d) { int n = __builtin_ctz(d); d &= d - 1; pin_cfg(m, p, n); } }
/* USB OTG FS */
static u32 daint(F4 *s) { u32 v = 0; for (int i = 0; i < 6; i++) if (s->in[i].intr & s->d[4] & 1) v |= 1u << i; return v; }
static u32 gintsts(F4 *s) { return 0x04000020u | (s->qn ? 16 : 0) | (daint(s) & s->d[7] ? 1 << 18 : 0); }
static void usb_irq(MCU *m) { F4 *s = m->p; cpu_line(&m->c, 67, (s->g[2] & 1) && (gintsts(s) & s->g[6])); }
static void push(F4 *s, int ep, int st, const u8 *b, int len) { if (s->qn == 16) return; Rx *r = &s->q[(s->qh + s->qn++) & 15]; r->sts = ep | len << 4 | st << 17; if (len) memcpy(r->d, b, len); }
static int f4_tok(MCU *m, int pid, int ep, u8 *buf, int len) {
    F4 *s = m->p; if (ep > 5) return -3; In *i = &s->in[ep]; Out *o = &s->out[ep];
    if (pid == TOK_SETUP) { if (s->qn > 12) return -1; push(s, 0, 6, buf, 8); push(s, 0, 4, NULL, 0); s->in[0].ctl = (s->in[0].ctl | 1 << 17) & ~(1u << 21); s->out[0].ctl = (s->out[0].ctl | 1 << 17) & ~(1u << 21); usb_irq(m); return 8; }
    if (ep && !((pid == TOK_IN ? i->ctl : o->ctl) >> 15 & 1)) return -3;
    if (pid == TOK_OUT) {
        if (o->ctl >> 21 & 1) return -2;
        if (!(o->ctl >> 31) || o->ctl >> 17 & 1 || s->qn > 12) return -1;
        push(s, ep, 2, buf, len); push(s, ep, 3, NULL, 0); o->ctl = (o->ctl & ~0x80000000u) | 1 << 17; o->intr |= 1; usb_irq(m); return len; }
    if (i->ctl >> 21 & 1) return -2;
    if (!(i->ctl >> 31) || i->ctl >> 17 & 1) return -1;
    int n = i->tsiz & 0x7f; if (i->n < n) return -1;
    memcpy(buf, i->f, n); i->n = 0; i->ctl &= ~0x80000000u; i->intr |= 1; i->tsiz = 0; usb_irq(m); return n;
}
static void f4_busreset(MCU *m) { F4 *s = m->p; for (int i = 1; i < 6; i++) { s->in[i].ctl &= ~0x80008000u; s->out[i].ctl &= ~0x80008000u; } s->d[0] &= ~0x7f0u; usb_irq(m); }
static void f4_pins(MCU *m) { F4 *s = m->p; usb_attach(m, (s->g[14] >> 16 & 1) && !(s->d[1] & 2) && (s->rcc[13] >> 7 & 1)); }
static u32 otg_rd(CPU *c, u32 o) {
    MCU *m = c->board; F4 *s = m->p;
    if (o >= 0x1000 && o < 0x7000) { u32 v = 0; if (s->rdpos < 64) memcpy(&v, s->cur + s->rdpos, 4); s->rdpos += 4; return v; }
    switch (o) {
    case 0x10: return 0x80000000; case 0x14: return gintsts(s); case 0x1c: return s->qn ? s->q[s->qh].sts : 0;
    case 0x20: { if (!s->qn) return 0; Rx *r = &s->q[s->qh]; s->qh = (s->qh + 1) & 15; s->qn--; memcpy(s->cur, r->d, 64); s->rdpos = 0; usb_irq(m); usb_kick(m); return r->sts; }
    case 0x808: return 6 | (u32)(c->cyc / 180000 & 0x3fff) << 8; case 0x818: return daint(s); }
    if (o < 0x140) return s->g[o / 4];
    if (o >= 0x800 && o < 0x840) return s->d[(o - 0x800) / 4];
    if (o >= 0x900 && o < 0x9c0) { In *i = &s->in[(o - 0x900) / 32]; switch (o & 31) { case 0: return i->ctl | (i == s->in ? 1 << 15 : 0); case 8: return i->intr; case 16: return i->tsiz; case 24: return 16; } }
    if (o >= 0xb00 && o < 0xbc0) { Out *i = &s->out[(o - 0xb00) / 32]; switch (o & 31) { case 0: return i->ctl | (i == s->out ? 1 << 15 : 0); case 8: return i->intr; case 16: return i->tsiz; } }
    cpu_halt(c, "read of USB register %03x: not modelled (pc %08x)", o, c->r[15]); return 0;
}
static u32 epctl(u32 old, u32 v, bool in) {
    u32 r = (v & 0x3f3fffffu & ~(1u << 17)) | (old & 0x80020000u);          // EPENA is only set, NAKSTS follows CNAK/SNAK
    if (v >> 31) r |= 0x80000000u; if (v >> 26 & 1) r &= ~(1u << 17); if (v >> 27 & 1) r |= 1 << 17; if (in && v >> 30 & 1) r &= ~0x80000000u; return r & ~0x3c000000u;
}
static void otg_wr(CPU *c, u32 o, u32 v) {
    MCU *m = c->board; F4 *s = m->p;
    if (o >= 0x1000 && o < 0x7000) { In *i = &s->in[(o >> 12) - 1]; if (i->n < 124) { memcpy(i->f + i->n, &v, 4); i->n += 4; } usb_kick(m); return; }
    if (o == 0x10) { if (v & 0x20) { int n = v >> 6 & 31; for (int i = 0; i < 6; i++) if (n == 16 || n == i) s->in[i].n = 0; } if (v & 0x10) s->qn = 0; return; }
    if (o < 0x140) { s->g[o / 4] = v; f4_pins(m); usb_irq(m); return; }
    if (o >= 0x800 && o < 0x840) { s->d[(o - 0x800) / 4] = v; f4_pins(m); usb_irq(m); return; }
    if (o >= 0x900 && o < 0x9c0) { In *i = &s->in[(o - 0x900) / 32]; switch (o & 31) { case 0: i->ctl = epctl(i->ctl, v, true); usb_kick(m); return; case 8: i->intr &= ~v; usb_irq(m); return; case 16: i->tsiz = v; return; } }
    if (o >= 0xb00 && o < 0xbc0) { Out *i = &s->out[(o - 0xb00) / 32]; switch (o & 31) { case 0: i->ctl = epctl(i->ctl, v, false); usb_kick(m); return; case 8: i->intr &= ~v; return; case 16: i->tsiz = v; return; } }
    cpu_halt(c, "write of %08x to USB register %03x: not modelled (pc %08x)", v, o, c->r[15]);
}
static double adc_in(MCU *m, int u, int ch) {
    if (u != 2) return ch == 18 ? (.76 + (m->temp - 25) * .0025) / 3.3 : ch < 8 ? pin_adc(m, ch) : ch < 10 ? pin_adc(m, 16 + ch - 8) : ch < 16 ? pin_adc(m, 32 + ch - 10) : 0;
    static const short p[16] = { 0, 1, 2, 3, 86, 87, 88, 89, 90, 83, 32, 33, 34, 35, 84, 85 }; return ch < 16 ? pin_adc(m, p[ch]) : 0;
}
static const u32 spi_base[4] = { 0x40013000, 0x40003800, 0x40003c00, 0x40013400 };
static u32 rd(CPU *c, u32 a, int sz) {
    MCU *m = c->board; F4 *s = m->p; u32 o = a & 0x3ff;
    if (a >= 0x40020000 && a < 0x40022000 && o < 40) { int p = (a - 0x40020000) >> 10; if (o == 16) { u32 v = 0; for (int i = 0; i < 16; i++) v |= (u32)pin_read(m, p * 16 + i) << i; return v; } return s->gpio[p][o / 4]; }
    if (a >> 16 == 0x5000) return otg_rd(c, a & 0xffff);
    if (a >= 0x40023800 && a < 0x40023898) { u32 v = s->rcc[o / 4 & 63]; if (o == 0) v |= (v & 1) << 1 | (v >> 16 & 1) << 17 | (v >> 24 & 1) << 25 | (v >> 26 & 1) << 27 | (v >> 28 & 1) << 29; if (o == 8) v = (v & ~12u) | (v & 3) << 2; return v; }
    if (a == 0x40023c00) return s->acr;
    { int t = tim_of(a); if (t && o < 80 && o != 0x24) return o == 0x14 ? 0 : s->tim[t][o / 4]; }        // not the counter itself
    if (a == 0x40007000) return s->pwr[0]; if (a == 0x40007004) return 0x4000 | (s->pwr[0] & 0x30000);
    if (a >= 0x40012000 && a < 0x40012300) { Adc *x = &s->adc[(a >> 8) & 3]; switch (a & 0xff) { case 0: return x->sr | (x->done && c->cyc >= x->done ? 2 : 0); case 4: return x->cr1; case 8: return x->cr2; case 12: return x->smpr[0]; case 16: return x->smpr[1]; case 0x2c: case 0x30: case 0x34: return x->sqr[((a & 0xff) - 0x2c) / 4]; case 0x4c: x->done = 0; return x->dr; } }
    if (a == 0x40012304) return s->ccr;
    for (int i = 0; i < 4; i++) if ((a & ~0x3ffu) == spi_base[i]) { Spi *x = &s->spi[i]; bool rdy = c->cyc >= x->ready; switch (o) { case 0: return x->cr1; case 4: return x->cr2; case 8: return (rdy ? 2 : 0x80) | (rdy && x->rx); case 12: x->rx = false; return x->dr; } }
    if (a >= 0x1fff7a10 && a < 0x1fff7a1c) { u32 v = 0; memcpy(&v, s->uid + (a - 0x1fff7a10), sz); return v; }
    if (a >= 0x40002850 && a < 0x400028a0) return s->bkp[(o - 0x50) / 4];
    if (a == 0x4000300c) return 0;
    cpu_halt(c, "read of %08x: this STM32F446 register is not modelled (pc %08x)", a, c->r[15]); return 0;
}
static void wr(CPU *c, u32 a, int sz, u32 v) {
    MCU *m = c->board; F4 *s = m->p; u32 o = a & 0x3ff; (void)sz;
    if (a >= 0x40020000 && a < 0x40022000 && o < 40) { int p = (a - 0x40020000) >> 10; u32 *r = s->gpio[p], d;
        switch (o / 4) { case ODR: odr_set(m, p, v); return; case BSRR: odr_set(m, p, (r[ODR] & ~(v >> 16)) | (v & 0xffff)); return; case IDR: return; case OSPEEDR: case LCKR: r[o / 4] = v; return;
        case AFRL: case AFRH: d = r[o / 4] ^ v; r[o / 4] = v; for (int i = 0; i < 8; i++) if (d >> 4 * i & 15) pin_cfg(m, p, i + (o / 4 == AFRH ? 8 : 0)); return;
        case OTYPER: d = r[OTYPER] ^ v; r[OTYPER] = v; for (int i = 0; i < 16; i++) if (d >> i & 1) pin_cfg(m, p, i); return;
        default: d = r[o / 4] ^ v; r[o / 4] = v; for (int i = 0; i < 16; i++) if (d >> 2 * i & 3) pin_cfg(m, p, i); return; } }
    if (a >> 16 == 0x5000) { otg_wr(c, a & 0xffff, v); return; }
    if (a >= 0x40023800 && a < 0x40023898) { s->rcc[o / 4 & 63] = v; if (o == 0x34) f4_pins(m); if (o == 0x14 && v >> 7 & 1) memset(s->g, 0, sizeof s->g); return; }
    if (a == 0x40023c00) { s->acr = v; return; }
    { int t = tim_of(a); if (t && o < 80 && o != 0x24) { s->tim[t][o / 4] = v; tim_update(m, t); return; } }
    if (a == 0x40007000 || a == 0x40007004) { s->pwr[o / 4] = v; return; }
    if (a >= 0x40012000 && a < 0x40012300) { int u = a >> 8 & 3; Adc *x = &s->adc[u]; switch (a & 0xff) { case 0: x->sr &= v; if (!(v & 2)) x->done = 0; return; case 4: x->cr1 = v; return;
        case 8: x->cr2 = v & ~0x40000000u; if (v >> 30 & 1 && v & 1) { x->sr |= 16; x->dr = adc_code(m, adc_in(m, u, x->sqr[2] & 31), 4095); x->done = c->cyc + us_cyc(m, 5); } return;
        case 12: x->smpr[0] = v; return; case 16: x->smpr[1] = v; return; case 0x2c: case 0x30: case 0x34: x->sqr[((a & 0xff) - 0x2c) / 4] = v; return; } }
    if (a == 0x40012304) { s->ccr = v; return; }
    for (int i = 0; i < 4; i++) if ((a & ~0x3ffu) == spi_base[i]) { Spi *x = &s->spi[i]; switch (o) { case 0: x->cr1 = v; return; case 4: x->cr2 = v; return;
        case 12: x->dr = buses.spi ? buses.spi(buses.spi_dev, m, i + 1, v & 255) : 255; x->rx = true; x->ready = c->cyc + (u64)(8 * 4 * (2 << (x->cr1 >> 3 & 7))); return; } }
    if (a >= 0x40002850 && a < 0x400028a0) { s->bkp[(o - 0x50) / 4] = v; return; }
    if (a == 0x40003000) { if (v == 0xcccc) s->iwdg_on = true; if (s->iwdg_on && (v == 0xaaaa || v == 0xcccc)) cpu_set_event(c, EV_WDT, c->cyc + (u64)(m->hz * (4 << s->iwdg_pr) * (s->iwdg_rlr + 1) / 32000)); return; }
    if (a == 0x40003004) { s->iwdg_pr = v & 7; return; }
    if (a == 0x40003008) { s->iwdg_rlr = v & 0xfff; return; }
    cpu_halt(c, "write of %08x to %08x: this STM32F446 register is not modelled (pc %08x)", v, a, c->r[15]);
}
static void event(CPU *c, int ev) {
    MCU *m = c->board;
    if (ev == EV_USB) usb_event(m);
    if (ev == EV_DEV) dev_uart_event(m);
    if (ev == EV_WDT) { ev_fault(m, "watchdog", "the watchdog reset the board"); c->reset_req = true; cpu_stop = true; }
}
static void reset(MCU *m) {
    F4 *s = m->p; usb_attach(m, false); memset(s, 0, offsetof(F4, flash));
    s->rcc[0] = 0x83; s->rcc[12] = 0x00100000; s->iwdg_rlr = 0xfff; s->d[1] = 2; s->gpio[0][MODER] = 0xa8000000; s->gpio[1][MODER] = 0x280; s->gpio[0][PUPDR] = 0x64000000; s->gpio[1][PUPDR] = 0x100;
    for (int p = 0; p < 8; p++) for (int i = 0; i < 16; i++) pin_cfg(m, p, i);
    cpu_reset(&m->c, 0x08008000);   // the 32 KiB bootloader of the Leviathan jumps here
}
void stm32f4_init(MCU *m) {
    F4 *s = m->p = xcalloc(sizeof *s); CPU *c = &m->c; memset(s->flash, 0xff, sizeof s->flash);
    if (load_file(m->fw, s->flash + 0x8000, sizeof s->flash - 0x8000) <= 0) { perror(m->fw); exit(3); }
    memcpy(s->uid, "SIMULATOR 04", 12); m->hz = 180e6; m->npin = 128; m->port_bits = 16;
    c->v7 = 1; c->nprio_bits = 4; c->flash = s->flash; c->fbase = 0x08000000; c->fsize = sizeof s->flash; c->ram = s->ram; c->rbase = 0x20000000; c->rsize = sizeof s->ram;
    c->mmio_rd = rd; c->mmio_wr = wr; c->on_event = event; c->board = m;
    m->reset = reset; m->usb_tok = f4_tok; m->usb_bus_reset = f4_busreset; m->pins_changed = f4_pins;
}
