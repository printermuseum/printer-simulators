// ATSAM4E8E (data sheet Atmel-11157): the processor of the Duet 2. PIO, clocks, flash controller, USB device port (UDP),
// AFEC0/1, USARTs as SPI masters, TWI, watchdog, the PWM and TC units as PWM outputs.
#include <string.h>
#include <stddef.h>
#include <stdlib.h>
#include "board.h"
typedef struct { u32 rx[2][16], len[2]; int full, rd, wr, pos; u8 in[64]; int nin; } Ep;    // full: bit 0/1 = bank filled
typedef struct { u32 mr, brgr, rtor, ttgr; int rhr; bool rx; u64 ready; } Us;
typedef struct { u32 mmr, iadr, cwgr; bool started, nack, rx, stopped; u8 rhr; u64 ready; } Tw;
typedef struct { u32 mr, emr, acr, chsr, cselr, isr, cdor, diffr, cgr, cocr[16], data[16], last; u64 done; u32 busy; } Afe;
typedef struct {
    struct { u32 psr, osr, odsr, owsr, pusr, ppdsr, ab[2], pull_set; } pio[5];
    u32 pcs[2], scsr, mor, plla, mckr, pusb, fmr, wdt_mr, scfg[16], cmcc; bool frdy;
    u32 csr[8], imr, glb, faddr, txvc, isr; Ep ep[8];
    Us us[2]; Tw tw[2]; Afe af[2];
    u32 pwm_sr, pwm[4][8], tc[9][16];
    u32 save[4]; bool uidmode;
    u8 flash[512 * 1024], ram[128 * 1024], uid[16];
} SM;
static const short afe_pin[2][16] = { { 17, 18, 19, 20, 32, 33, 64 + 13, 64 + 15, 64 + 12, 64 + 29, 64 + 30, 64 + 31, 64 + 26, 64 + 27, 64 + 0, -1 }, { 34, 35, 21, 22, 64 + 1, 64 + 2, 64 + 3, 64 + 4, -2, -2, -2, -2, -2, -2, -2, -2 } };

/* PWM outputs: unit 0-3 = PWM channel (all these pins are its L output), 4.. = TC channel output A, 13.. = output B (the pins Klipper's hard_pwm.c knows) */
#define PA(n) (n)
#define PB(n) (32 + (n))
#define PC(n) (64 + (n))
static const struct { u8 pin, unit; char f; } tpin[] = {
    { PA(19), 0, 'B' }, { PB(5), 0, 'B' }, { PC(0), 0, 'B' }, { PC(13), 0, 'B' }, { PA(20), 1, 'B' }, { PB(12), 1, 'A' }, { PC(1), 1, 'B' }, { PC(15), 1, 'B' },
    { PA(16), 2, 'C' }, { PA(30), 2, 'A' }, { PB(13), 2, 'A' }, { PC(2), 2, 'B' }, { PA(15), 3, 'C' }, { PC(3), 3, 'B' }, { PC(22), 3, 'B' },
    { PA(0), 4, 'B' }, { PA(15), 5, 'B' }, { PA(26), 6, 'B' }, { PC(23), 7, 'B' }, { PC(26), 8, 'B' }, { PC(29), 9, 'B' }, { PC(5), 10, 'B' }, { PC(8), 11, 'B' }, { PC(11), 12, 'B' },
    { PA(1), 13, 'B' }, { PA(16), 14, 'B' }, { PA(27), 15, 'B' }, { PC(24), 16, 'B' }, { PC(27), 17, 'B' }, { PC(30), 18, 'B' }, { PC(6), 19, 'B' }, { PC(9), 20, 'B' }, { PC(12), 21, 'B' } };
static int tpin_of(SM *s, int pin) {
    int p = pin >> 5, n = pin & 31; char f = 'A' + (s->pio[p].ab[0] >> n & 1) + 2 * (s->pio[p].ab[1] >> n & 1);
    for (unsigned i = 0; i < sizeof tpin / sizeof *tpin; i++) if (tpin[i].pin == pin && tpin[i].f == f) return i;
    return -1;
}
static void pwm_update(MCU *m, int unit) {
    SM *s = m->p; double d = 0;
    if (unit < 4) { u32 *r = s->pwm[unit]; if (!(s->pwm_sr >> unit & 1) || !r[3]) return; if (r[0] & 0x10300) { cpu_halt(&m->c, "PWM channel %d: only left aligned, normal polarity, no dead time is modelled", unit); return; } d = (double)r[1] / r[3]; }
    else { int b = unit >= 13; u32 *r = s->tc[(unit - 4) % 9], md = r[1] >> (b ? 24 : 16) & 15; if (!(r[8] & 1) || !md) return;
        if ((r[1] & 0xe000) != 0xc000 || !r[7]) { cpu_halt(&m->c, "TC channel %d: only the up-to-RC waveform is modelled", (unit - 4) % 9); return; }
        if (md == 5) d = 1; else if (md == 10) d = 0; else if (md == 6) d = (double)r[b ? 6 : 5] / r[7]; else { cpu_halt(&m->c, "TC channel %d: this output mode is not modelled", (unit - 4) % 9); return; } }
    for (unsigned i = 0; i < sizeof tpin / sizeof *tpin; i++) if (tpin[i].unit == unit && m->pin[tpin[i].pin].mode == 2 && tpin_of(s, tpin[i].pin) == (int)i) pin_duty(m, tpin[i].pin, d > 1 ? 1 : d);
}
static void pin_cfg(MCU *m, int p, int n) {
    SM *s = m->p; Pin *q = &m->pin[p * 32 + n]; u32 b = 1u << n; bool gpio = s->pio[p].psr & b;
    // The weak pull-ups that act after reset are left out until the program sets them itself: the board's own resistors win (assumed)
    q->pull = !(s->pio[p].pull_set & b) ? 0 : !(s->pio[p].pusr & b) ? 1 : !(s->pio[p].ppdsr & b) ? -1 : 0;
    q->mode = gpio ? 0 : tpin_of(s, p * 32 + n) >= 0 ? 2 : 3; q->oe = gpio && (s->pio[p].osr & b); q->out = s->pio[p].odsr >> n & 1; pin_update(m, p * 32 + n);
}
static void pio_all(MCU *m, int p, u32 bits) { while (bits) { int n = __builtin_ctz(bits); bits &= bits - 1; pin_cfg(m, p, n); } }
/* USB */
static void usb_irq(MCU *m) {
    SM *s = m->p; for (int i = 0; i < 8; i++) if (s->csr[i] & 0x4f) s->isr |= 1u << i; else s->isr &= ~(1u << i);
    cpu_line(&m->c, 35, (s->isr & (s->imr | 1 << 12)) != 0);
}
static void ep_cnt(SM *s, int i) { Ep *e = &s->ep[i]; s->csr[i] = (s->csr[i] & ~0x7ff0000u) | (e->full >> e->rd & 1 ? e->len[e->rd] << 16 : 0); }
static int sm_tok(MCU *m, int pid, int ep, u8 *buf, int len) {
    SM *s = m->p; if (ep > 7 || !(s->csr[ep] >> 15 & 1) || s->txvc & 0x100) return -3; Ep *e = &s->ep[ep]; u32 *c = &s->csr[ep];
    if (pid == TOK_SETUP) { e->full = 1; e->rd = e->wr = e->pos = 0; e->nin = 0; memcpy(e->rx[0], buf, 8); e->len[0] = 8; *c = (*c & ~0x30u) | 4; ep_cnt(s, ep); usb_irq(m); return 8; }
    if (*c & 0x20) { *c |= 8; usb_irq(m); return -2; }
    if (pid == TOK_OUT) {
        int two = ep != 0; if (*c & 4 || e->full >> e->wr & 1) return -1;
        memcpy(e->rx[e->wr], buf, len); e->len[e->wr] = len; e->full |= 1 << e->wr; *c |= e->wr ? 0x40 : 2; if (e->rd == e->wr) e->pos = 0; if (two) e->wr ^= 1;
        ep_cnt(s, ep); usb_irq(m); return len;
    }
    if (!(*c & 0x10)) return -1;
    len = e->nin; memcpy(buf, e->in, len); e->nin = 0; *c = (*c & ~0x10u) | 1; usb_irq(m); return len;
}
static void sm_busreset(MCU *m) { SM *s = m->p; memset(s->csr, 0, sizeof s->csr); memset(s->ep, 0, sizeof s->ep); s->faddr = 0x100; s->isr |= 1 << 12; usb_irq(m); }
static void sm_pins(MCU *m) { SM *s = m->p; usb_attach(m, (s->txvc >> 9 & 1) && (s->pcs[1] >> 3 & 1) && (s->scsr >> 7 & 1)); }
static void csr_wr(MCU *m, int i, u32 v) {
    SM *s = m->p; Ep *e = &s->ep[i]; u32 old = s->csr[i], keep = old & v & 0x4f;
    s->csr[i] = keep | (v & 0x87a0) | ((old | v) & 0x10) | (old & 0x7ff0800);
    u32 gone = old & ~keep & 0x46;
    if (gone & 6) { e->full &= ~1; if (i && e->rd == 0) e->rd = 1; e->pos = 0; }
    if (gone & 0x40) { e->full &= ~2; if (e->rd == 1) e->rd = 0; e->pos = 0; }
    ep_cnt(s, i); usb_irq(m); usb_kick(m);
}
static double adc_in(MCU *m, int u, int ch) { int p = afe_pin[u][ch]; return p == -1 ? (1.44 + (m->temp - 27) * .0047) / 3.3 : p < 0 ? 0 : pin_adc(m, p); }
static bool afe_done(CPU *c, Afe *a) { if (a->busy && c->cyc >= a->done) { a->isr |= a->busy | 1 << 24; a->busy = 0; } return true; }
static int ul(u32 a, u32 b0, u32 step, int n) { return a >= b0 && a < b0 + step * n ? (int)((a - b0) / step) : -1; }

static u32 rd(CPU *c, u32 a, int sz) {
    MCU *m = c->board; SM *s = m->p; int u, o = a & 0xfff; (void)sz;
    if ((u = ul(a, 0x400e0e00, 0x200, 5)) >= 0) { o = a & 0x1ff; switch (o) {
        case 0x08: return s->pio[u].psr; case 0x18: return s->pio[u].osr; case 0x38: return s->pio[u].odsr; case 0x68: return s->pio[u].pusr; case 0x98: return s->pio[u].ppdsr; case 0xa8: return s->pio[u].owsr;
        case 0x3c: { u32 v = 0; for (int i = 0; i < 32; i++) v |= (u32)pin_read(m, u * 32 + i) << i; return v; }
        case 0x70: case 0x74: return s->pio[u].ab[(o - 0x70) / 4]; } goto bad; }
    if ((u = ul(a, 0x400a0000, 0x4000, 2)) >= 0) { Us *x = &s->us[u]; switch (o) { case 4: return x->mr; case 0x14: return c->cyc >= x->ready ? 0x202 | x->rx : 0; case 0x18: x->rx = false; return x->rhr; case 0x20: return x->brgr; } goto bad; }
    if ((u = ul(a, 0x400a8000, 0x4000, 2)) >= 0) { Tw *x = &s->tw[u]; switch (o) {
        case 4: return x->mmr; case 0x0c: return x->iadr; case 0x10: return x->cwgr; case 0x30: x->rx = false;
            if (x->started && !x->stopped) { int b = buses.i2c ? buses.i2c(buses.i2c_dev, m, u, 2, 0) : 255; u8 r = x->rhr; x->rhr = b; x->rx = true; x->ready = c->cyc + us_cyc(m, 22.5); return r; }
            return x->rhr;
        case 0x20: { if (c->cyc < x->ready) return 0; u32 v = 4 | (x->started ? 0 : 1) | (x->rx ? 2 : 0) | (x->nack ? 0x100 : 0); if (x->nack) { x->nack = false; x->started = false; } if (x->stopped && x->started) { x->started = false; v |= 1; } return v; } } goto bad; }
    if ((u = ul(a, 0x400b0000, 0x4000, 2)) >= 0) { Afe *x = &s->af[u]; afe_done(c, x); switch (o) {
        case 4: return x->mr; case 8: return x->emr; case 0x1c: return x->chsr; case 0x20: x->isr &= ~(1u << 24); return x->last; case 0x30: return x->isr; case 0x54: return x->cgr; case 0x5c: return x->cdor; case 0x60: return x->diffr; case 0x64: return x->cselr;
        case 0x68: x->isr &= ~(1u << x->cselr); return x->data[x->cselr]; case 0x6c: return x->cocr[x->cselr]; case 0x94: return x->acr; } goto bad; }
    if (a >> 12 == 0x40084) { switch (o) {
        case 0: return (u32)(c->cyc / 120000) & 0x7ff; case 4: return s->glb; case 8: return s->faddr; case 0x18: return s->imr | 1 << 12; case 0x1c: return s->isr; case 0x28: return 0; case 0x74: return s->txvc; }
        if (o >= 0x30 && o < 0x50) return s->csr[(o - 0x30) / 4];
        if (o >= 0x50 && o < 0x70) { Ep *e = &s->ep[(o - 0x50) / 4]; if (e->pos >= 64) return 0; return ((u8 *)e->rx[e->rd])[e->pos++]; } goto bad; }
    if (a >> 12 == 0x40000) { if (o == 0x0c) return s->pwm_sr; if ((u = ul(a, 0x40000200, 0x20, 4)) >= 0 && (o & 31) < 0x14) return s->pwm[u][(o & 31) / 4]; goto bad; }
    if ((u = ul(a, 0x40090000, 0x4000, 3)) >= 0 && o < 0xc0) { int k = (o & 63) / 4; if (k == 1 || (k > 4 && k < 8)) return s->tc[u * 3 + (o >> 6)][k]; goto bad; }
    switch (a) {
    case 0x400e0408: return s->scsr | 1; case 0x400e0418: return s->pcs[0]; case 0x400e0508: return s->pcs[1]; case 0x400e0420: return s->mor; case 0x400e0424: return 0x10000 | 12000000 / 512; case 0x400e0428: return s->plla; case 0x400e0430: return s->mckr; case 0x400e0438: return s->pusb;
    case 0x400e0468: return 0x20000 | 8 | (s->mor & 1) | (s->plla ? 2 : 0) | (s->mor >> 24 & 1) << 16;
    case 0x400e0a00: return s->fmr; case 0x400e0a08: return s->frdy; case 0x400e1854: return s->wdt_mr; case 0x400e1858: return 0; case 0x400e1804: return 0x10000;
    case 0x400c400c: return s->cmcc & 1; case 0x400c4008: return 0; }
    if (a >= 0x400e0200 && a < 0x400e0400) { if (a >= 0x400e0240 && a < 0x400e0280) return s->scfg[(a - 0x400e0240) / 4]; return 0; }
bad: cpu_halt(c, "read of %08x: this SAM4E register is not modelled (pc %08x)", a, c->r[15]); return 0;
}
static void wr(CPU *c, u32 a, int sz, u32 v) {
    MCU *m = c->board; SM *s = m->p; int u, o = a & 0xfff; (void)sz;
    if ((u = ul(a, 0x400e0e00, 0x200, 5)) >= 0) { o = a & 0x1ff; u32 old, *r; 
#define P s->pio[u]
        switch (o) {
        case 0x30: v = P.odsr | v; goto ods; case 0x34: v = P.odsr & ~v; goto ods; case 0x38: v = (P.odsr & ~P.owsr) | (v & P.owsr);
        ods: old = P.odsr; P.odsr = v; pio_all(m, u, old ^ v); return;
        case 0x00: r = &P.psr; v = *r | v; break; case 0x04: r = &P.psr; v = *r & ~v; break; case 0x10: r = &P.osr; v = *r | v; break; case 0x14: r = &P.osr; v = *r & ~v; break;
        case 0x60: P.pull_set |= v; pio_all(m, u, v); r = &P.pusr; v = *r | v; break; case 0x64: P.pull_set |= v; pio_all(m, u, v); r = &P.pusr; v = *r & ~v; break;
        case 0x90: r = &P.ppdsr; v = *r | v; break; case 0x94: r = &P.ppdsr; v = *r & ~v; break;
        case 0xa0: P.owsr |= v; return; case 0xa4: P.owsr &= ~v; return; case 0x70: case 0x74: r = &P.ab[(o - 0x70) / 4]; break; case 0x44: case 0x54: case 0x24: return; default: goto bad; }
        old = *r; *r = v; pio_all(m, u, old ^ v); return; }
#undef P
    if ((u = ul(a, 0x400a0000, 0x4000, 2)) >= 0) { Us *x = &s->us[u]; switch (o) { case 0: if (v & 0x0c) x->rx = false; return; case 4: x->mr = v; return; case 0x0c: return; case 0x20: x->brgr = v; return; case 0x24: x->rtor = v; return; case 0x28: x->ttgr = v; return;
        case 0x1c: if ((x->mr & 15) != 14) { cpu_halt(c, "USART%d used as something else than an SPI master: not modelled", u); return; }
            x->rhr = buses.spi ? buses.spi(buses.spi_dev, m, u + 1, v & 255) : 255; x->rx = true; x->ready = c->cyc + 8 * (x->brgr & 0xffff); return; } goto bad; }
    if ((u = ul(a, 0x400a8000, 0x4000, 2)) >= 0) { Tw *x = &s->tw[u]; int ad = x->mmr >> 16 & 127;
        int (*b)(void *, MCU *, int, int, int) = buses.i2c;
        switch (o) { case 4: x->mmr = v; return; case 0x0c: x->iadr = v; return; case 0x10: x->cwgr = v; return; case 0x28: return;
        case 0: if (v & 0x80) { x->started = x->rx = x->nack = x->stopped = false; return; }
            if (v & 1 && x->mmr >> 12 & 1) { int n = x->mmr >> 8 & 3, ok = b && b(buses.i2c_dev, m, u, 0, ad << 1); while (ok && n--) b(buses.i2c_dev, m, u, 1, x->iadr >> 8 * n & 255); if (ok) ok = b(buses.i2c_dev, m, u, 0, ad << 1 | 1);
                x->stopped = false; x->ready = c->cyc + us_cyc(m, 22.5 * (3 + (x->mmr >> 8 & 3))); if (!ok) { x->nack = true; return; } x->started = true; x->rhr = b(buses.i2c_dev, m, u, 2, 0); x->rx = true; }
            if (v & 2) { if (x->started) { if (b) b(buses.i2c_dev, m, u, 3, 0); x->stopped = true; if (!(x->mmr >> 12 & 1)) x->ready = c->cyc + us_cyc(m, 5); } }
            return;
        case 0x34: x->ready = c->cyc + us_cyc(m, x->started ? 22.5 : 45); if (!x->started) { if (!b || !b(buses.i2c_dev, m, u, 0, ad << 1)) { x->nack = true; return; } x->started = true; x->stopped = false; } b(buses.i2c_dev, m, u, 1, v & 255); return; } goto bad; }
    if ((u = ul(a, 0x400b0000, 0x4000, 2)) >= 0) { Afe *x = &s->af[u]; afe_done(c, x); switch (o) {
        case 0: if (v & 1) memset(x, 0, sizeof *x);
            if (v & 2) { u32 on = x->chsr; for (int i = 0; i < 16; i++) if (on >> i & 1) x->data[i] = x->last = adc_code(m, adc_in(m, u, i), 4095); x->busy = on; x->done = c->cyc + us_cyc(m, 4); }
            return;
        case 4: x->mr = v; return; case 8: x->emr = v; return; case 0x14: x->chsr |= v; return; case 0x18: x->chsr &= ~v; return; case 0x28: return; case 0x54: x->cgr = v; return; case 0x5c: x->cdor = v; return; case 0x60: x->diffr = v; return; case 0x64: x->cselr = v & 15; return; case 0x6c: x->cocr[x->cselr] = v; return; case 0x94: x->acr = v; return; } goto bad; }
    if (a >> 12 == 0x40084) { switch (o) {
        case 4: s->glb = v; return; case 8: s->faddr = v; return; case 0x10: s->imr |= v & 0xff; usb_irq(m); return; case 0x14: s->imr &= ~v; usb_irq(m); return; case 0x20: s->isr &= ~(v & 0x3f00); usb_irq(m); return;
        case 0x28: for (int i = 0; i < 8; i++) if (v >> i & 1) memset(&s->ep[i], 0, sizeof s->ep[i]); return; case 0x74: s->txvc = v; sm_pins(m); return; }
        if (o >= 0x30 && o < 0x50) { csr_wr(m, (o - 0x30) / 4, v); return; }
        if (o >= 0x50 && o < 0x70) { Ep *e = &s->ep[(o - 0x50) / 4]; if (e->nin < 64) e->in[e->nin++] = v; return; } goto bad; }
    if (a >> 12 == 0x40000) { if (o == 4) { s->pwm_sr |= v & 15; for (int i = 0; i < 4; i++) if (v >> i & 1) pwm_update(m, i); return; } if (o == 8) { s->pwm_sr &= ~v; return; }
        if ((u = ul(a, 0x40000200, 0x20, 4)) >= 0 && (o & 31) < 0x14) { int k = (o & 31) / 4; s->pwm[u][k == 2 ? 1 : k == 4 ? 3 : k] = v; pwm_update(m, u); return; } goto bad; }
    if ((u = ul(a, 0x40090000, 0x4000, 3)) >= 0 && o < 0xc0) { int k = (o & 63) / 4, n = u * 3 + (o >> 6); u32 *r = s->tc[n];       // word 8 holds "running"
        if (k == 0) { if (v & 1) r[8] = 1; if (v & 2) r[8] = 0; } else if (k == 1 || (k > 4 && k < 8)) r[k] = v; else goto bad;
        pwm_update(m, 4 + n); pwm_update(m, 13 + n); return; }
    switch (a) {
    case 0x400e0400: s->scsr |= v; sm_pins(m); return; case 0x400e0404: s->scsr &= ~v; sm_pins(m); return; case 0x400e0410: s->pcs[0] |= v; return; case 0x400e0414: s->pcs[0] &= ~v; return; case 0x400e0500: s->pcs[1] |= v; sm_pins(m); return; case 0x400e0504: s->pcs[1] &= ~v; return;
    case 0x400e0420: if ((v >> 16 & 255) == 0x37) s->mor = v & 0xff00ffff; return; case 0x400e0428: s->plla = v; return; case 0x400e0430: s->mckr = v; return; case 0x400e0438: s->pusb = v; return;
    case 0x400e0a00: s->fmr = v; return;
    case 0x400e0a04: if (v >> 24 != 0x5a) return;
        if ((v & 255) == 14 && !s->uidmode) { memcpy(s->save, s->flash, 16); memcpy(s->flash, s->uid, 16); s->uidmode = true; s->frdy = false; return; }
        if ((v & 255) == 15 && s->uidmode) { memcpy(s->flash, s->save, 16); s->uidmode = false; s->frdy = true; return; }
        if ((v & 255) == 12) { ev_fault(m, "bootloader", "the firmware sent the board to its USB bootloader"); return; } goto bad;
    case 0x400e1800: if (v >> 24 == 0xa5 && v & 1) { c->reset_req = true; cpu_stop = true; } return;
    case 0x400e1850: if (v >> 24 != 0xa5) return; goto kick;
    case 0x400e1854: s->wdt_mr = v; kick: if (s->wdt_mr >> 15 & 1 || !(s->wdt_mr >> 13 & 1)) cpu_set_event(c, EV_WDT, NEVER); else cpu_set_event(c, EV_WDT, c->cyc + (u64)((s->wdt_mr & 0xfff) * 128 / 32768.0 * m->hz)); return;
    case 0x400c4008: s->cmcc = v; return; }
    if (a >= 0x400e0240 && a < 0x400e0280) { s->scfg[(a - 0x400e0240) / 4] = v; return; }
bad: cpu_halt(c, "write of %08x to %08x: this SAM4E register is not modelled (pc %08x)", v, a, c->r[15]);
}
static void event(CPU *c, int ev) {
    MCU *m = c->board;
    if (ev == EV_USB) usb_event(m);
    if (ev == EV_DEV) dev_uart_event(m);
    if (ev == EV_WDT) { ev_fault(m, "watchdog", "the watchdog reset the board"); c->reset_req = true; cpu_stop = true; }
}
static void reset(MCU *m) {
    SM *s = m->p; usb_attach(m, false); if (s->uidmode) memcpy(s->flash, s->save, 16);
    memset(s, 0, offsetof(SM, flash)); s->frdy = true; s->txvc = 0x100;
    for (int p = 0; p < 5; p++) { s->pio[p].psr = ~0u; s->pio[p].ppdsr = ~0u; pio_all(m, p, ~0u); }
    cpu_reset(&m->c, 0x00400000);
}
void sam4e_init(MCU *m) {
    SM *s = m->p = xcalloc(sizeof *s); CPU *c = &m->c; memset(s->flash, 0xff, sizeof s->flash);
    if (load_file(m->fw, s->flash, sizeof s->flash) <= 0) { perror(m->fw); exit(3); }
    memcpy(s->uid, "SIMULATED-SAM4E8", 16); m->hz = 120e6; m->npin = 160; m->port_bits = 32;
    c->v7 = 1; c->nprio_bits = 4; c->flash = s->flash; c->fbase = 0x00400000; c->fsize = sizeof s->flash; c->ram = s->ram; c->rbase = 0x20000000; c->rsize = sizeof s->ram;
    c->mmio_rd = rd; c->mmio_wr = wr; c->on_event = event; c->board = m;
    m->reset = reset; m->usb_tok = sm_tok; m->usb_bus_reset = sm_busreset; m->pins_changed = sm_pins;
}
