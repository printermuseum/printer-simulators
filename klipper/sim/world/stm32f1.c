// STM32F103xE (reference manual RM0008): clocks, GPIO, ADC1, timers as PWM, USB full speed, watchdog.
#include <string.h>
#include <stddef.h>
#include "board.h"
typedef struct {
    u32 rcc[16], flash_acr, afio[8], pwr[2], bkp[64];
    u32 crl[5], crh[5], odr[5];
    u32 tim[8][20];                 // TIM1..TIM8
    u32 adc_sr, adc_cr1, adc_cr2, adc_smpr[2], adc_sqr[3], adc_dr; u64 adc_done;
    u32 epr[8], cntr, istr, daddr, btable; u16 pma[256]; u8 full[8];
    u32 iwdg_pr, iwdg_rlr; bool iwdg_on;
    u8 flash[512 * 1024], ram[64 * 1024], uid[12];
} F1;

/* pins */
static void pin_cfg(MCU *m, int port, int n) {
    F1 *s = m->p; Pin *q = &m->pin[port * 16 + n];
    u32 f = ((n < 8 ? s->crl[port] : s->crh[port]) >> (n & 7) * 4) & 15; int mode = f & 3, cnf = f >> 2, o = s->odr[port] >> n & 1;
    q->pull = 0; q->oe = 0;
    if (!mode) { q->mode = cnf == 0 ? 1 : 0; if (cnf == 2) q->pull = o ? 1 : -1; }
    else if (cnf & 2) q->mode = 2;
    else { q->mode = 0; if (cnf == 1 && o) q->oe = 0; else q->oe = 1; q->out = o; }
    if (port == 0 && (n == 14 || n == 12)) m->pins_changed(m);
    pin_update(m, port * 16 + n);
}
static void odr_set(MCU *m, int port, u32 v) {
    F1 *s = m->p; u32 d = (s->odr[port] ^ v) & 0xffff; s->odr[port] = v & 0xffff;
    while (d) { int n = __builtin_ctz(d); d &= d - 1; pin_cfg(m, port, n); }
}
/* timers as PWM: channel -> pin, with the remap Klipper chooses */
static void tim_update(MCU *m, int t) {
    F1 *s = m->p; u32 *r = s->tim[t], mapr = s->afio[1];
    for (int ch = 0; ch < 4; ch++) {
        int pin = -1;
        if (t == 1) { static const int a[4] = { 0, 1, 2, 3 }, p1[4] = { 15, 19, 2, 3 }, p2[4] = { 0, 1, 26, 27 }; int k = mapr >> 8 & 3; pin = k == 1 ? p1[ch] : k == 2 ? p2[ch] : k == 3 ? (int[]){ 15, 19, 26, 27 }[ch] : a[ch]; }
        if (t == 2) { static const int a[4] = { 6, 7, 16, 17 }, p[4] = { 20, 21, 16, 17 }, f[4] = { 38, 39, 40, 41 }; int k = mapr >> 10 & 3; pin = k == 3 ? f[ch] : k == 2 ? p[ch] : a[ch]; }
        if (t == 3) pin = (mapr >> 12 & 1 ? 60 : 22) + ch;
        if (pin < 0 || !(r[8] >> (4 * ch) & 1) || !(r[0] & 1)) continue;
        if (m->pin[pin].mode == 2) pin_duty(m, pin, (double)r[13 + ch] / (r[11] + 1));
    }
}
/* USB */
static void usb_irq(MCU *m) {
    F1 *s = m->p; s->istr &= ~0x801fu;
    for (int i = 0; i < 8; i++) if (s->epr[i] & 0x8080) { s->istr |= 0x8000 | i | (s->epr[i] & 0x8000 ? 16 : 0); break; }
    cpu_line(&m->c, 20, (s->istr & s->cntr & 0xff00) != 0);
}
static int attach_ok(MCU *m) {
    F1 *s = m->p; if ((s->cntr & 3) || !(s->rcc[7] >> 23 & 1)) return 0;
    // SKR Mini E3 V2: PA14 low switches the 1.5k pull-up of D+ on (Klipper config/generic-bigtreetech-skr-mini-e3-v2.0.cfg)
    Pin *p = &m->pin[14]; if (strcmp(m->type, "skr-mini-e3-v2") == 0 && !(p->mode == 0 && p->oe && !p->out)) return 0;
    p = &m->pin[12]; return !(p->mode == 0 && p->oe && !p->out);
}
static void f1_pins(MCU *m) { usb_attach(m, attach_ok(m)); }
static u8 *pma(F1 *s, u32 off) { return (u8 *)s->pma + (off & 511); }
static int f1_tok(MCU *m, int pid, int ep, u8 *buf, int len) {
    F1 *s = m->p; int i;
    for (i = 0; i < 8; i++) if ((int)(s->epr[i] & 15) == ep && ((s->epr[i] >> 12 & 3) || (s->epr[i] >> 4 & 3))) break;
    if (i == 8) return -3;
    u32 *e = &s->epr[i]; int dbl = (*e & 0x700) == 0x100, st = pid == TOK_IN ? *e >> 4 & 3 : *e >> 12 & 3;
    u16 *d = s->pma + (s->btable + i * 8) / 2;
    if (pid == TOK_SETUP) {
        memcpy(pma(s, d[2]), buf, 8); d[3] = (d[3] & 0xfc00) | 8; *e = (*e & ~0x3030u) | 0x2020 | 0x8800; usb_irq(m); return 8;
    }
    if (st == 1) return -2;
    if (st != 3) return -1;
    if (pid == TOK_OUT) {
        int b = 1;
        if (dbl) { if (s->full[i]) return -1; b = *e >> 14 & 1; }
        memcpy(pma(s, d[b * 2]), buf, len); d[b * 2 + 1] = (d[b * 2 + 1] & 0xfc00) | len;
        *e = (*e ^ 0x4000) & ~0x0800u; if (!dbl) *e = (*e & ~0x3000u) | 0x2000;
        *e |= 0x8000;
    } else {
        int b = 0;
        if (dbl) { b = *e >> 6 & 1; if (s->full[i]) return -1; }
        len = d[b * 2 + 1] & 0x3ff; if (len > 64) len = 64; memcpy(buf, pma(s, d[b * 2]), len);
        *e ^= 0x40; if (!dbl) *e = (*e & ~0x30u) | 0x20;
        *e |= 0x80;
    }
    // double buffering: after a packet the endpoint waits if the program still owns the next buffer (DTOG == SW_BUF)
    if (dbl) s->full[i] = !((*e >> 14 ^ *e >> 6) & 1);
    usb_irq(m); return len;
}
static void f1_busreset(MCU *m) { F1 *s = m->p; memset(s->epr, 0, sizeof s->epr); memset(s->full, 0, 8); s->istr |= 0x400; s->daddr = 0; usb_irq(m); }

static double adc_in(MCU *m, int ch) {
    if (ch == 16) return (1.43 - (m->temp - 25) * 0.0043) / 3.3;
    int p = ch < 8 ? ch : ch < 10 ? 16 + ch - 8 : 32 + ch - 10; return pin_adc(m, p);
}
static int port_of(u32 a) { return a >= 0x40010800 && a < 0x40011c00 ? (int)(a - 0x40010800) >> 10 : -1; }
static int tim_of(u32 a) {
    if (a >= 0x40000000 && a < 0x40001800) return (a >> 10 & 7) + 1;
    if ((a & ~0x3ffu) == 0x40012c00) return 0;
    if ((a & ~0x3ffu) == 0x40013400) return 7;
    return -1;
}
static u32 rd(CPU *c, u32 a, int sz) {
    MCU *m = c->board; F1 *s = m->p; (void)sz; int p, o = a & 0x3fc;
    if ((p = port_of(a)) >= 0 && p < 5) switch (o) {
        case 0: return s->crl[p]; case 4: return s->crh[p]; case 12: return s->odr[p]; case 16: case 20: return 0;
        case 8: { u32 v = 0; for (int i = 0; i < 16; i++) v |= (u32)pin_read(m, p * 16 + i) << i; return v; }
        case 24: return 0; }
    if ((a & ~0x3ffu) == 0x40021000) {
        if (o == 0) return s->rcc[0] | (s->rcc[0] & 0x10000 ? 0x20000 : 0) | (s->rcc[0] & 0x1000000 ? 0x2000000 : 0) | (s->rcc[0] & 1 ? 2 : 0);
        if (o == 4) return (s->rcc[1] & ~12u) | (s->rcc[1] & 3) << 2;
        if (o < 64) return s->rcc[o / 4];
    }
    if (a == 0x40022000) return s->flash_acr;
    if ((a & ~0x3ffu) == 0x40010000 && o < 32) return s->afio[o / 4];
    if ((a & ~0x3ffu) == 0x40007000 && o < 8) return s->pwr[o / 4];
    if ((a & ~0x3ffu) == 0x40006c00 && o < 256) return s->bkp[o / 4];
    if ((a & ~0x3ffu) == 0x40012400) switch (o) {
        case 0: return s->adc_sr | (s->adc_done && c->cyc >= s->adc_done ? 2 : 0);
        case 4: return s->adc_cr1; case 8: return s->adc_cr2 & ~0xcu; case 12: return s->adc_smpr[0]; case 16: return s->adc_smpr[1];
        case 0x2c: case 0x30: case 0x34: return s->adc_sqr[(o - 0x2c) / 4];
        case 0x4c: s->adc_done = 0; s->adc_sr &= ~2u; return s->adc_dr; }
    if ((p = tim_of(a)) >= 0 && o < 80) return s->tim[p][o / 4];
    if ((a & ~0x3ffu) == 0x40005c00) {
        if (o < 32) return s->epr[o / 4];
        switch (o) { case 0x40: return s->cntr; case 0x44: return s->istr; case 0x48: return 0; case 0x4c: return s->daddr; case 0x50: return s->btable; }
    }
    if (a >= 0x40006000 && a < 0x40006400) return s->pma[(a & 0x3ff) >> 2];
    if (a >= 0x1ffff7e8 && a < 0x1ffff7f4) { u32 v = 0; memcpy(&v, s->uid + (a - 0x1ffff7e8), sz); return v; }
    if (a == 0x4000300c) return 0;
    cpu_halt(c, "read of %08x: this STM32F103 register is not modelled (pc %08x)", a, c->r[15]); return 0;
}
static void wr(CPU *c, u32 a, int sz, u32 v) {
    MCU *m = c->board; F1 *s = m->p; (void)sz; int p, o = a & 0x3fc;
    if ((p = port_of(a)) >= 0 && p < 5) switch (o) {
        case 0: case 4: { u32 *r = o ? &s->crh[p] : &s->crl[p], d = *r ^ v; *r = v; for (int i = 0; i < 8; i++) if (d >> (4 * i) & 15) pin_cfg(m, p, i + (o ? 8 : 0)); return; }
        case 12: odr_set(m, p, v); return;
        case 16: odr_set(m, p, (s->odr[p] & ~(v >> 16)) | (v & 0xffff)); return;
        case 20: odr_set(m, p, s->odr[p] & ~v); return; }
    if ((a & ~0x3ffu) == 0x40021000 && o < 64) {
        s->rcc[o / 4] = v; if (o == 0x1c) f1_pins(m); return; }
    if (a == 0x40022000) { s->flash_acr = v; return; }
    if ((a & ~0x3ffu) == 0x40010000 && o < 32) { s->afio[o / 4] = v; return; }
    if ((a & ~0x3ffu) == 0x40007000 && o < 8) { s->pwr[o / 4] = v; return; }
    if ((a & ~0x3ffu) == 0x40006c00 && o < 256) { s->bkp[o / 4] = v; return; }
    if ((a & ~0x3ffu) == 0x40012400) switch (o) {
        case 0: s->adc_sr &= v; if (!(v & 2)) s->adc_done = 0; return;
        case 4: s->adc_cr1 = v; return;
        case 8: s->adc_cr2 = v;
            if (v & 0x400000) { s->adc_sr |= 16; s->adc_dr = adc_code(m, adc_in(m, s->adc_sqr[2] & 31), 4095); s->adc_done = c->cyc + us_cyc(m, 9); }
            return;
        case 12: s->adc_smpr[0] = v; return; case 16: s->adc_smpr[1] = v; return;
        case 0x2c: case 0x30: case 0x34: s->adc_sqr[(o - 0x2c) / 4] = v; return; }
    if ((p = tim_of(a)) >= 0 && o < 80) { s->tim[p][o / 4] = v; tim_update(m, p); return; }
    if ((a & ~0x3ffu) == 0x40005c00) {
        if (o < 32) { u32 *e = &s->epr[o / 4], old = *e;
            *e = (old & 0x0800) | (v & 0x070f) | (old & v & 0x8080) | ((old ^ v) & 0x7070); if (v & 0x7070) s->full[o / 4] = 0; usb_irq(m); usb_kick(m); return; }
        switch (o) { case 0x40: s->cntr = v; if (v & 1) { s->istr = 0; memset(s->epr, 0, sizeof s->epr); } usb_irq(m); f1_pins(m); return;
            case 0x44: s->istr &= v | 0x8000; usb_irq(m); return; case 0x4c: s->daddr = v; return; case 0x50: s->btable = v & 0xfff8; return; }
    }
    if (a >= 0x40006000 && a < 0x40006400) { s->pma[(a & 0x3ff) >> 2] = v; return; }
    if (a == 0x40003000) { if (v == 0xcccc) s->iwdg_on = true;
        if (s->iwdg_on && (v == 0xaaaa || v == 0xcccc)) cpu_set_event(c, EV_WDT, c->cyc + (u64)(m->hz * (4 << s->iwdg_pr) * (s->iwdg_rlr + 1) / 40000)); return; }
    if (a == 0x40003004) { s->iwdg_pr = v & 7; return; }
    if (a == 0x40003008) { s->iwdg_rlr = v & 0xfff; return; }
    cpu_halt(c, "write of %08x to %08x: this STM32F103 register is not modelled (pc %08x)", v, a, c->r[15]);
}
static void event(CPU *c, int ev) {
    MCU *m = c->board;
    if (ev == EV_USB) usb_event(m);
    if (ev == EV_DEV) dev_uart_event(m);
    if (ev == EV_WDT) { ev_fault(m, "watchdog", "the watchdog reset the board"); c->reset_req = true; cpu_stop = true; }
}
static void reset(MCU *m) {
    F1 *s = m->p; usb_attach(m, false);
    memset(s, 0, offsetof(F1, flash));
    s->rcc[0] = 0x83; s->rcc[5] = 0x14; s->iwdg_rlr = 0xfff;
    for (int p = 0; p < 5; p++) { s->crl[p] = s->crh[p] = 0x44444444; for (int i = 0; i < 16; i++) pin_cfg(m, p, i); }
    s->crh[0] = 0x88844444; s->odr[0] = 0xa000; s->crl[1] = 0x44484444; s->odr[1] = 0x10;    // SWD/JTAG pins after reset
    for (int i = 13; i < 16; i++) pin_cfg(m, 0, i);
    cpu_reset(&m->c, 0x08007000);   // the 28 KiB bootloader of the SKR Mini E3 jumps here
}
void stm32f1_init(MCU *m) {
    F1 *s = m->p = xcalloc(sizeof *s); CPU *c = &m->c;
    m->hz = 72e6; m->npin = 80; m->port_bits = 16;
    memset(s->flash, 0xff, sizeof s->flash);
    if (load_file(m->fw, s->flash + 0x7000, sizeof s->flash - 0x7000) <= 0) { perror(m->fw); __builtin_exit(3); }
    memcpy(s->uid, "SIMULATOR 01", 12);
    c->v7 = 1; c->nprio_bits = 4; c->flash = s->flash; c->fbase = 0x08000000; c->fsize = sizeof s->flash; c->ram = s->ram; c->rbase = 0x20000000; c->rsize = sizeof s->ram;
    c->mmio_rd = rd; c->mmio_wr = wr; c->on_event = event; c->board = m;
    m->reset = reset; m->usb_tok = f1_tok; m->usb_bus_reset = f1_busreset; m->pins_changed = f1_pins;
}
