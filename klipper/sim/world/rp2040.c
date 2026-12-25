// RP2040 (datasheet RP-008371-DS): one Cortex-M0+ core, resets, clocks, GPIO, timer, PWM, ADC, USB device, watchdog,
// flash over SSI. The start-up code in the first 256 bytes of flash is run as the boot ROM would run it.
// Simplified: the core runs at its final 200 MHz from the first instruction, core 1 stays asleep.
#include <string.h>
#include <stddef.h>
#include <stdlib.h>
#include "board.h"
typedef struct {
    u32 resets, clk[10][2], xosc_ctrl, xosc_start, pll[2][4], vreg, wd_ctrl, wd_load, wd_tick, wd_scratch[8], psm[3], reason;
    u32 out, oe, ctl[30], pad[31], qctl[6], qpad[7];
    u32 alarm, tim_inte, tim_intr; u64 tim0; bool armed;
    u32 slice[8][5];
    u32 adc_cs, adc_res; u64 adc_done;
    u32 usb[40]; u8 dp[4096], sel[16][2];
    u32 ssi[64]; u8 rx[32]; int nrx, prx, fidx; u8 fcmd;
    u8 flash[2 * 1024 * 1024], ram[264 * 1024], uid[8];
} RP;
enum { DEV_ADDR = 0, SIE_CTRL = 19, SIE_STATUS = 20, BUFF_STATUS = 22, EP_STALL_ARM = 26, MUXING = 29, INTE = 36, INTF = 37 };
#define TICKS(c, s) (((c)->cyc - (s)->tim0) * 3 / 50)       // 12 MHz from 200 MHz

static void pin_cfg(MCU *m, int n) {
    RP *s = m->p; Pin *q = &m->pin[n]; u32 pd = s->pad[n + 1], f = s->ctl[n] & 31, ov = s->ctl[n] >> 12 & 3;
    q->pull = f == 31 ? 0 : pd & 8 ? 1 : pd & 4 ? -1 : 0;     // after reset only the weak pull-down acts: the resistors on the board win (assumed)
    q->out = s->out >> n & 1; q->oe = (s->oe >> n & 1) && !(pd & 128); if (ov == 2) q->oe = 0;
    q->mode = !(pd & 64) ? 1 : f == 5 || f == 31 ? 0 : f == 4 ? 2 : 3; if (f != 5) q->oe = 0;
    pin_update(m, n);
}
static void sio(MCU *m, u32 out, u32 oe) {
    RP *s = m->p; u32 d = ((s->out ^ out) | (s->oe ^ oe)) & 0x3fffffff; s->out = out; s->oe = oe;
    while (d) { int n = __builtin_ctz(d); d &= d - 1; pin_cfg(m, n); }
}
static void pwm_update(MCU *m, int k) {
    RP *s = m->p; u32 *r = s->slice[k];
    for (int i = 0; i < 4; i++) { int p = (k * 2) + (i & 1) + (i & 2) * 8; if (p < 30 && m->pin[p].mode == 2 && r[0] & 1) { double d = (double)(r[3] >> (i & 1 ? 16 : 0) & 0xffff) / (r[4] + 1.0); pin_duty(m, p, d > 1 ? 1 : d); } }
}
/* USB */
static u16 *bctl(RP *s, int ep, int out, int b) { return (u16 *)(s->dp + 0x80 + ep * 8 + out * 4 + b * 2); }
static u32 usb_ints(RP *s) { return (s->usb[BUFF_STATUS] ? 16 : 0) | (s->usb[SIE_STATUS] >> 19 & 1) << 12 | (s->usb[SIE_STATUS] >> 17 & 1) << 16; }
static void usb_irq(MCU *m) { RP *s = m->p; cpu_line(&m->c, 5, ((usb_ints(s) & s->usb[INTE]) | s->usb[INTF]) != 0); }
static int rp_tok(MCU *m, int pid, int ep, u8 *buf, int len) {
    RP *s = m->p; if (pid == TOK_SETUP) { memcpy(s->dp, buf, 8); s->usb[SIE_STATUS] |= 1 << 17; s->usb[EP_STALL_ARM] = 0; usb_irq(m); return 8; }
    int out = pid == TOK_OUT; u32 ec = 0; if (ep) { memcpy(&ec, s->dp + 8 * ep + out * 4, 4); if (!(ec >> 31)) return -3; }
    int dbl = ec >> 30 & 1, b = dbl ? s->sel[ep][out] : 0; u16 *q = bctl(s, ep, out, b);
    if (*q & 0x800 && (ep || s->usb[EP_STALL_ARM] >> (out ? 1 : 0) & 1)) return -2;
    if (!(*q & 0x400) || (out ? *q & 0x8000 : !(*q & 0x8000))) return -1;
    u32 off = (ep ? ec & 0xffc0 : 0x100) + b * 64; if (off + 64 > sizeof s->dp) { cpu_halt(&m->c, "USB buffer outside its memory"); return -3; }
    if (out) { if (len > (*q & 0x3ff)) return -3; memcpy(s->dp + off, buf, len); *q = (*q & ~0x7ffu) | 0x8000 | len; }
    else { len = *q & 0x3ff; if (len > 64) len = 64; memcpy(buf, s->dp + off, len); *q &= ~0x8400u; }
    if (dbl) s->sel[ep][out] ^= 1;
    s->usb[BUFF_STATUS] |= 1u << (ep * 2 + out); usb_irq(m); return len;
}
static void rp_busreset(MCU *m) { RP *s = m->p; s->usb[SIE_STATUS] |= 1 << 19 | 1 << 16; memset(s->sel, 0, sizeof s->sel); usb_irq(m); }
static void rp_pins(MCU *m) { RP *s = m->p; usb_attach(m, !(s->resets >> 24 & 1) && (s->usb[SIE_CTRL] >> 16 & 1) && (s->usb[MUXING] & 1)); }
/* flash chip on the SSI: only what the start-up code and the unique id need */
static void flash_byte(RP *s, u8 v) {
    u8 r = 0; if (!s->fidx) s->fcmd = v; else switch (s->fcmd) { case 0x35: r = 2; break; case 0x4b: if (s->fidx >= 5 && s->fidx < 13) r = s->uid[s->fidx - 5]; }
    s->fidx++; if (s->nrx < 32) s->rx[(s->prx + s->nrx++) & 31] = r;
}
static void resets_set(MCU *m, u32 v) {
    RP *s = m->p; u32 now = v & ~s->resets; s->resets = v & 0x1ffffff;
    if (now >> 24 & 1) { memset(s->usb, 0, sizeof s->usb); memset(s->sel, 0, sizeof s->sel); usb_irq(m); rp_pins(m); }
    if (now >> 0 & 1) s->adc_cs = 0;
    if (now >> 14 & 1) memset(s->slice, 0, sizeof s->slice);
    if (now >> 21 & 1) { s->tim0 = m->c.cyc; s->armed = false; s->tim_inte = s->tim_intr = 0; cpu_line(&m->c, 0, false); cpu_set_event(&m->c, EV_TIMER, NEVER); }
    if (now >> 5 & 1) for (int i = 0; i < 30; i++) { s->ctl[i] = 31; pin_cfg(m, i); }
    if (now >> 8 & 1) for (int i = 0; i < 30; i++) { s->pad[i + 1] = 0x56; pin_cfg(m, i); }
}
static double adc_in(MCU *m, int ch) { return ch == 4 ? (.706 - (m->temp - 27) * .001721) / 3.3 : ch < 4 ? pin_adc(m, 26 + ch) : 0; }
static u32 per_rd(CPU *c, u32 a) {     // plain registers, address without the atomic-access alias
    MCU *m = c->board; RP *s = m->p; u32 o = a & 0xfff;
    switch (a >> 14) {
    case 0x40000000 >> 14: if (o == 0) return 0x20002927; if (o == 4) return 2; break;                     // SYSINFO: chip version 2 (B2)
    case 0x40008000 >> 14: if (o < 120) { int k = o / 12; if (o % 12 < 8) return s->clk[k][o % 12 / 4]; return k == 4 ? 1u << (s->clk[k][0] & 3) : k == 5 ? 1u << (s->clk[k][0] & 1) : 1; } if (o == 0x78) return 0; break;
    case 0x4000c000 >> 14: if (o == 0) return s->resets; if (o == 8) return ~s->resets & 0x1ffffff; break;
    case 0x40010000 >> 14: if (o < 12) return s->psm[o / 4]; if (o == 12) return 0x1ffff; break;
    case 0x40014000 >> 14: if (o < 240) return o & 4 ? s->ctl[o / 8] : 0; break;
    case 0x40018000 >> 14: if (o < 48) return o & 4 ? s->qctl[o / 8] : 0; break;
    case 0x4001c000 >> 14: if (o < 124) return s->pad[o / 4]; break;
    case 0x40020000 >> 14: if (o < 28) return s->qpad[o / 4]; break;
    case 0x40024000 >> 14: if (o == 0) return s->xosc_ctrl; if (o == 4) return (s->xosc_ctrl >> 12 & 0xfff) == 0xfab ? 0x80001000 : 0; if (o == 12) return s->xosc_start; break;
    case 0x40028000 >> 14: case 0x4002c000 >> 14: if (o < 16) { u32 *p = s->pll[(a >> 14) - (0x40028000 >> 14)]; return p[o / 4] | (o == 0 && !(p[1] & 0x21) ? 0x80000000 : 0); } break;
    case 0x4004c000 >> 14: if (o == 0) return (s->adc_cs & ~4u) | (c->cyc >= s->adc_done ? 0x100 : 0); if (o == 4) return s->adc_res; break;
    case 0x40050000 >> 14: if (o < 160) return s->slice[o / 20][o % 20 / 4]; if (o == 0xa0) { u32 v = 0; for (int i = 0; i < 8; i++) v |= (s->slice[i][0] & 1) << i; return v; } break;
    case 0x40054000 >> 14: { u64 t = TICKS(c, s); switch (o) { case 0x08: case 0x24: return t >> 32; case 0x0c: case 0x28: return t; case 0x10: return s->alarm; case 0x20: return s->armed; case 0x34: return s->tim_intr; case 0x38: return s->tim_inte; case 0x40: return s->tim_intr & s->tim_inte; } break; }
    case 0x40058000 >> 14: if (o == 0) return s->wd_ctrl; if (o == 8) return s->reason; if (o >= 12 && o < 44) return s->wd_scratch[(o - 12) / 4]; if (o == 0x2c) return s->wd_tick | (s->wd_tick >> 9 & 1) << 10; break;
    case 0x40064000 >> 14: if (o == 0) return s->vreg | 0x1000; if (o < 12) return 0; break;
    case 0x50110000 >> 14: if (o == 0x8c) return usb_ints(s); if (o == 0x98) return (usb_ints(s) & s->usb[INTE]) | s->usb[INTF]; if (o < 160) return s->usb[o / 4] | (o == 0x50 && m->attached ? 1 << 2 : 0); break;
    }
    cpu_halt(c, "read of %08x: this RP2040 register is not modelled (pc %08x)", a, c->r[15]); return 0;
}
static void per_wr(CPU *c, u32 a, u32 v) {
    MCU *m = c->board; RP *s = m->p; u32 o = a & 0xfff;
    switch (a >> 14) {
    case 0x40008000 >> 14: if (o < 120 && o % 12 < 8) { s->clk[o / 12][o % 12 / 4] = v; return; } if (o == 0x78) return; break;
    case 0x4000c000 >> 14: if (o == 0) { resets_set(m, v); return; } if (o == 4) return; break;
    case 0x40010000 >> 14: if (o < 12) { s->psm[o / 4] = v; return; } break;
    case 0x40014000 >> 14: if (o < 240 && o & 4) { s->ctl[o / 8] = v; pin_cfg(m, o / 8); pwm_update(m, o / 16 & 7); return; } break;
    case 0x40018000 >> 14: if (o < 48 && o & 4) { s->qctl[o / 8] = v; if (o == 12) { s->fidx = 0; } return; } break;
    case 0x4001c000 >> 14: if (o < 124) { s->pad[o / 4] = v; if (o && o < 121) { pin_cfg(m, o / 4 - 1); pwm_update(m, (o / 4 - 1) / 2 & 7); } return; } break;
    case 0x40020000 >> 14: if (o < 28) { s->qpad[o / 4] = v; return; } break;
    case 0x40024000 >> 14: if (o == 0) { s->xosc_ctrl = v; return; } if (o == 12) { s->xosc_start = v; return; } break;
    case 0x40028000 >> 14: case 0x4002c000 >> 14: if (o < 16) { s->pll[(a >> 14) - (0x40028000 >> 14)][o / 4] = v; return; } break;
    case 0x4004c000 >> 14: if (o == 0) { s->adc_cs = v; if (v & 4 && v & 1) { s->adc_res = adc_code(m, adc_in(m, v >> 12 & 7), 4095); s->adc_done = c->cyc + us_cyc(m, 2); } return; } break;
    case 0x40050000 >> 14: if (o < 160) { s->slice[o / 20][o % 20 / 4] = v; pwm_update(m, o / 20); return; } break;
    case 0x40054000 >> 14: switch (o) {
        case 0: case 4: if (v) break; s->tim0 = c->cyc; return;
        case 0x10: s->alarm = v; s->armed = true; cpu_set_event(c, EV_TIMER, s->tim0 + ((TICKS(c, s) + (u32)(v - (u32)TICKS(c, s))) * 50 + 2) / 3); return;
        case 0x20: if (v & 1) { s->armed = false; cpu_set_event(c, EV_TIMER, NEVER); } return;
        case 0x34: s->tim_intr &= ~v; cpu_line(c, 0, s->tim_intr & s->tim_inte & 1); return;
        case 0x38: s->tim_inte = v; cpu_line(c, 0, s->tim_intr & s->tim_inte & 1); return; }
        break;
    case 0x40058000 >> 14:
        if (o == 0) { s->wd_ctrl = v & ~0x80000000u; if (v >> 31) { s->reason = 2; c->reset_req = true; cpu_stop = true; return; } }
        else if (o == 4) s->wd_load = v & 0xffffff; else if (o >= 12 && o < 44) { s->wd_scratch[(o - 12) / 4] = v; return; } else if (o == 0x2c) { s->wd_tick = v; return; } else break;
        cpu_set_event(c, EV_WDT, s->wd_ctrl >> 30 & 1 ? c->cyc + (u64)s->wd_load / 2 * 50 / 3 : NEVER); return;     // counts down by 2 per tick (erratum RP2040-E1)
    case 0x40064000 >> 14: if (o < 12) { if (!o) s->vreg = v & ~0x1000u; return; } break;
    case 0x50110000 >> 14:
        switch (o) {
        case 0x50: s->usb[SIE_STATUS] &= ~v; usb_irq(m); return;
        case 0x58: s->usb[BUFF_STATUS] &= ~v; usb_irq(m); usb_kick(m); return; }
        if (o < 160) { s->usb[o / 4] = v; usb_irq(m); rp_pins(m); usb_kick(m); return; } break;
    }
    cpu_halt(c, "write of %08x to %08x: this RP2040 register is not modelled (pc %08x)", v, a, c->r[15]);
}
static u32 rd(CPU *c, u32 a, int sz) {
    MCU *m = c->board; RP *s = m->p; u32 v = 0;
    if (a >> 28 == 13) switch (a & 0xfff) {
        case 0: return 0; case 4: for (int i = 0; i < 30; i++) v |= (u32)pin_read(m, i) << i; return v;
        case 0x10: return s->out; case 0x20: return s->oe; default: goto bad; }
    if (a >= 0x50100000 && a < 0x50101000) { memcpy(&v, s->dp + (a & 0xfff), sz); return v; }
    if (a >> 12 == 0x18000) { u32 o = a & 0xff; if (o == 0x28) return 6 | (s->nrx ? 8 : 0); if (o == 0x60) { if (!s->nrx) return 0; v = s->rx[s->prx]; s->prx = (s->prx + 1) & 31; if (!--s->nrx && (s->qctl[1] >> 8 & 3) != 2) s->fidx = 0; return v; } return s->ssi[o / 4]; }
    if (a >> 12 == 0x14000) return (a & 0xff) == 8 ? 6 : 0;
    if (a < 0x4000) switch (a) { case 0x14: return 0x80; case 0x18: return 0x101; case 0x10: return 0x4d; case 0x12: return 1; case 0x13: return 3; default: goto bad; }
    if (a >> 24 == 0x40 || (a >> 16) == 0x5011) { v = per_rd(c, a & ~0x3003u) >> (a & 3) * 8; return sz == 1 ? v & 255 : sz == 2 ? v & 0xffff : v; }
bad: cpu_halt(c, "read of %08x: not modelled on this RP2040 (pc %08x)", a, c->r[15]); return 0;
}
static void wr(CPU *c, u32 a, int sz, u32 v) {
    MCU *m = c->board; RP *s = m->p;
    if (a >> 28 == 13) switch (a & 0xfff) {
        case 0x10: sio(m, v, s->oe); return; case 0x14: sio(m, s->out | v, s->oe); return; case 0x18: sio(m, s->out & ~v, s->oe); return; case 0x1c: sio(m, s->out ^ v, s->oe); return;
        case 0x20: sio(m, s->out, v); return; case 0x24: sio(m, s->out, s->oe | v); return; case 0x28: sio(m, s->out, s->oe & ~v); return; case 0x2c: sio(m, s->out, s->oe ^ v); return; default: goto bad; }
    if (a >= 0x50100000 && a < 0x50101000) { memcpy(s->dp + (a & 0xfff), &v, sz); if ((a & 0xfff) >= 0x80 && (a & 0xfff) < 0x100) usb_kick(m); return; }
    if (a >> 12 == 0x18000) { u32 o = a & 0xff; if (o == 0x60) flash_byte(s, v); else { s->ssi[o / 4] = v; if (o == 8) s->fidx = s->nrx = 0; } return; }
    if (a >> 12 == 0x14000) return;
    if (a >> 24 == 0x40 || (a >> 16) == 0x5011) {
        if (sz == 1) v = (v & 255) * 0x01010101u; else if (sz == 2) v = (v & 0xffff) * 0x00010001u;     // narrow writes reach all byte lanes
        u32 b = a & ~0x3003u; int al = a >> 12 & 3;
        if (al) { bool w1c = (b & ~0xfffu) == 0x50110000 && ((b & 0xfff) == 0x50 || (b & 0xfff) == 0x58);
            u32 old = w1c ? 0 : per_rd(c, b); if (b >> 12 == 0x4004c) old &= ~4u; v = al == 1 ? old ^ v : al == 2 ? old | v : old & ~v; }
        per_wr(c, b, v); return; }
bad: cpu_halt(c, "write of %08x to %08x: not modelled on this RP2040 (pc %08x)", v, a, c->r[15]);
}
static int rom(CPU *c, u32 pc) {
    MCU *m = c->board;
    switch (pc) {
    case 0x100: switch (c->r[1]) { case 'I' | 'F' << 8: case 'E' | 'X' << 8: case 'F' | 'C' << 8: c->r[0] = 0x201; break; case 'U' | 'B' << 8: c->r[0] = 0x301; break; default: return 0; } break;
    case 0x200: break;                      // connect flash, leave XIP, flush the cache: nothing to do here
    case 0x300: ev_fault(m, "bootloader", "the firmware put the board into its USB bootloader"); cpu_halt(c, "in the USB bootloader"); usb_attach(m, false); return 1;
    default: return 0; }
    c->r[15] = c->r[14] & ~1u; return 1;
}
static void event(CPU *c, int ev) {
    MCU *m = c->board; RP *s = m->p;
    if (ev == EV_USB) usb_event(m);
    if (ev == EV_DEV) dev_uart_event(m);
    if (ev == EV_TIMER) { s->armed = false; s->tim_intr |= 1; cpu_line(c, 0, s->tim_inte & 1); }
    if (ev == EV_WDT) { ev_fault(m, "watchdog", "the watchdog reset the board"); s->reason = 1; c->reset_req = true; cpu_stop = true; }
}
static void reset(MCU *m) {
    RP *s = m->p; CPU *c = &m->c; u32 sc[8], why = s->reason; memcpy(sc, s->wd_scratch, sizeof sc); usb_attach(m, false);
    memset(s, 0, offsetof(RP, flash)); memcpy(s->wd_scratch, sc, sizeof sc); s->reason = why;
    s->resets = 0x1ffffff; for (int i = 0; i < 30; i++) { s->ctl[i] = 31; s->pad[i + 1] = 0x56; pin_cfg(m, i); }
    memcpy(s->ram + 0x41f00, s->flash, 256);    // the boot ROM copies the first 256 bytes to the end of RAM and jumps there
    cpu_reset(c, 0x10000100); c->r[14] = 0; c->r[13] = 0x20041f00; c->r[15] = 0x20041f00;
}
static u32 crc32m(const u8 *p, int n) { u32 c = ~0u; while (n--) { c ^= (u32)*p++ << 24; for (int i = 0; i < 8; i++) c = c >> 31 ? c << 1 ^ 0x04c11db7 : c << 1; } return c; }
void rp2040_init(MCU *m) {
    RP *s = m->p = xcalloc(sizeof *s); CPU *c = &m->c; memset(s->flash, 0xff, sizeof s->flash);
    u8 *f = malloc(8 << 20); int n = load_file(m->fw, f, 8 << 20); if (n <= 0) { perror(m->fw); exit(3); }
    u32 w[8]; memcpy(w, f, 8);
    if (w[0] == 0x0a324655) for (int i = 0; i + 512 <= n; i += 512) {      // UF2 blocks
        memcpy(w, f + i, 32); u32 a = w[3] - 0x10000000; if (w[0] != 0x0a324655 || w[1] != 0x9e5d5157 || (w[2] & 1)) continue;
        if (w[2] & 0x2000 && w[7] != 0xe48bff56) { fprintf(stderr, "%s: not for an RP2040\n", m->fw); exit(3); }
        if (w[4] > 476 || a > sizeof s->flash - w[4]) { fprintf(stderr, "%s: a block outside the flash\n", m->fw); exit(3); }
        memcpy(s->flash + a, f + i + 32, w[4]);
    } else memcpy(s->flash, f, n < (int)sizeof s->flash ? n : (int)sizeof s->flash);
    free(f); u32 want; memcpy(&want, s->flash + 252, 4);
    if (crc32m(s->flash, 252) != want) { fprintf(stderr, "%s: the start-up code has a wrong check sum, the boot ROM would refuse it\n", m->fw); exit(3); }
    memcpy(s->uid, "SIMULATE", 8); s->uid[7] += m->idx;
    m->hz = 200e6; m->npin = 30; m->port_bits = 0;
    c->v7 = 0; c->nprio_bits = 2; c->flash = s->flash; c->fbase = 0x10000000; c->fsize = sizeof s->flash; c->ram = s->ram; c->rbase = 0x20000000; c->rsize = sizeof s->ram;
    c->mmio_rd = rd; c->mmio_wr = wr; c->on_event = event; c->rom_call = rom; c->board = m;
    m->reset = reset; m->usb_tok = rp_tok; m->usb_bus_reset = rp_busreset; m->pins_changed = rp_pins;
}
