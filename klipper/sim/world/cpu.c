// Cortex-M interpreter. Integer ARMv6-M and ARMv7E-M as Klipper's builds use it; anything
// else stops the processor with a message instead of being guessed.
// Cycle counts are the documented typical ones (ALU 1, load/store 2, taken branch 2-3,
// exception entry 12-15) without flash wait states: close, not cycle exact.
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include "cpu.h"

bool cpu_stop;

void cpu_halt(CPU *c, const char *fmt, ...) {
    if (c->halted) return;
    va_list ap; va_start(ap, fmt);
    vsnprintf(c->why, sizeof c->why, fmt, ap);
    va_end(ap);
    c->halted = true; cpu_stop = true;
}
static void recalc(CPU *c) {
    u64 m = NEVER;
    for (int i = 0; i < EV_N; i++) if (c->ev[i] < m) m = c->ev[i];
    c->next_ev = m;
}
void cpu_set_event(CPU *c, int ev, u64 at) { c->ev[ev] = at; recalc(c); }
void cpu_irq(CPU *c, int irq, bool level) {
    if (level) { c->pend[irq >> 5] |= 1u << (irq & 31); c->irq_check = true; }
    else c->pend[irq >> 5] &= ~(1u << (irq & 31));
}

void cpu_line(CPU *c, int irq, bool level) {
    if (level) { c->line[irq >> 5] |= 1u << (irq & 31); c->irq_check = true; }
    else c->line[irq >> 5] &= ~(1u << (irq & 31));
}

/* ---------------- system control space ---------------- */
static void systick_arm(CPU *c, u32 load) {
    if (load && (c->st_ctrl & 1)) {
        c->st_run = true; c->st_reload = load; c->st_start = c->cyc;
        cpu_set_event(c, EV_SYSTICK, c->cyc + load + 1);
    } else { c->st_run = false; cpu_set_event(c, EV_SYSTICK, NEVER); }
}
static u32 scs_rd32(CPU *c, u32 a) {
    switch (a) {
    case 0xE0001000: return c->dwt_ctrl | 0x40000000;
    case 0xE0001004: return (c->dwt_ctrl & 1) ? (u32)(c->cyc - c->dwt_base) : 0;
    case 0xE000EDFC: return c->demcr;
    case 0xE000E010: { u32 v = c->st_ctrl | (c->st_flag ? 0x10000 : 0); c->st_flag = false; return v; }
    case 0xE000E014: return c->st_load;
    case 0xE000E018: { if (!c->st_run) return 0; u64 e = c->cyc - c->st_start; if (e > c->st_reload) e -= c->st_reload + 1; return (u32)(c->st_reload - e) & 0xffffff; }   // read right after the reload, before its event: counts from the top again
    case 0xE000E01C: return 0;
    case 0xE000ED00: return c->v7 ? 0x410FC241 : 0x410CC601;
    case 0xE000ED04: return c->ipsr | (c->pend_systick ? 1u << 26 : 0) | (c->pend_pendsv ? 1u << 28 : 0);
    case 0xE000ED08: return c->vtor;
    case 0xE000ED0C: return 0xFA050000;
    case 0xE000ED10: return c->scr;
    case 0xE000ED14: return c->ccr;
    case 0xE000ED24: { u32 v = 0; for (int i = 0; i < c->nact; i++) if (c->act[i] == 15) v = 1u << 11; return v; }      // SHCSR: SysTick active
    case 0xE000ED88: return 0;      // CPACR
    case 0xE000ED28: case 0xE000ED2C: case 0xE000ED30: case 0xE000ED34: case 0xE000ED38: return 0;
    }
    if (a >= 0xE000E100 && a < 0xE000E120) return c->en[(a >> 2) & 7];
    if (a >= 0xE000E180 && a < 0xE000E1A0) return c->en[(a >> 2) & 7];
    if (a >= 0xE000E200 && a < 0xE000E220) return c->pend[(a >> 2) & 7];
    if (a >= 0xE000E280 && a < 0xE000E2A0) return c->pend[(a >> 2) & 7];
    if (a >= 0xE000E300 && a < 0xE000E320) return 0;
    cpu_halt(c, "system register %08x read, not modelled (pc %08x)", a, c->r[15]);
    return 0;
}
static void scs_wr32(CPU *c, u32 a, u32 v) {
    switch (a) {
    case 0xE0001000: if ((v & 1) && !(c->dwt_ctrl & 1)) c->dwt_base = c->cyc;
                     c->dwt_ctrl = v & 1; return;
    case 0xE0001004: c->dwt_base = c->cyc - v; return;
    case 0xE000EDFC: c->demcr = v; return;
    case 0xE000E010: { u32 was = c->st_ctrl; c->st_ctrl = v & 7;
                       if (!(v & 1)) systick_arm(c, 0);
                       else if (!(was & 1)) systick_arm(c, c->st_load);
                       return; }
    case 0xE000E014: c->st_load = v & 0xffffff; return;
    case 0xE000E018: c->st_flag = false; systick_arm(c, c->st_load); return;
    case 0xE000ED04:
        if (v & (1u << 26)) c->pend_systick = true;
        if (v & (1u << 25)) c->pend_systick = false;
        if (v & (1u << 28)) c->pend_pendsv = true;
        if (v & (1u << 27)) c->pend_pendsv = false;
        c->irq_check = true; return;
    case 0xE000ED08: c->vtor = v & ~0x7fu; return;
    case 0xE000ED0C: if ((v >> 16) == 0x05FA && (v & 4)) { c->reset_req = true; cpu_stop = true; } return;
    case 0xE000ED10: c->scr = v; return;
    case 0xE000ED14: c->ccr = v; return;
    case 0xE000ED88: return;
    case 0xE000ED28: case 0xE000ED2C: case 0xE000ED24: return;
    }
    if (a >= 0xE000E100 && a < 0xE000E120) { c->en[(a >> 2) & 7] |= v; c->irq_check = true; return; }
    if (a >= 0xE000E180 && a < 0xE000E1A0) { c->en[(a >> 2) & 7] &= ~v; return; }
    if (a >= 0xE000E200 && a < 0xE000E220) { c->pend[(a >> 2) & 7] |= v; c->irq_check = true; return; }
    if (a >= 0xE000E280 && a < 0xE000E2A0) { c->pend[(a >> 2) & 7] &= ~v; return; }
    cpu_halt(c, "system register %08x = %08x, not modelled (pc %08x)", a, v, c->r[15]);
}
static u32 scs_rd(CPU *c, u32 a, int sz) {
    if (a >= 0xE000E400 && a < 0xE000E4F0) {
        u32 v = 0; for (int i = 0; i < sz; i++) v |= (u32)c->prio[16 + a - 0xE000E400 + i] << (8 * i);
        return v;
    }
    if (a >= 0xE000ED18 && a < 0xE000ED24) {
        u32 v = 0; for (int i = 0; i < sz; i++) v |= (u32)c->prio[4 + a - 0xE000ED18 + i] << (8 * i);
        return v;
    }
    u32 v = scs_rd32(c, a & ~3u) >> (8 * (a & 3));
    return sz == 4 ? v : v & ((1u << (8 * sz)) - 1);
}
static void scs_wr(CPU *c, u32 a, int sz, u32 v) {
    u8 mask = 0xff << (8 - c->nprio_bits);
    if (a >= 0xE000E400 && a < 0xE000E4F0) {
        for (int i = 0; i < sz; i++) c->prio[16 + a - 0xE000E400 + i] = (v >> (8 * i)) & mask;
        c->irq_check = true; return;
    }
    if (a >= 0xE000ED18 && a < 0xE000ED24) {
        for (int i = 0; i < sz; i++) c->prio[4 + a - 0xE000ED18 + i] = (v >> (8 * i)) & mask;
        c->irq_check = true; return;
    }
    if (sz != 4) { cpu_halt(c, "narrow write to system register %08x", a); return; }
    scs_wr32(c, a, v);
}

/* ---------------- memory ---------------- */
static inline u32 ld(const u8 *p, int sz) {
    if (sz == 4) { u32 v; memcpy(&v, p, 4); return v; }
    if (sz == 2) { u16 v; memcpy(&v, p, 2); return v; }
    return *p;
}
static inline void st(u8 *p, int sz, u32 v) {
    if (sz == 4) memcpy(p, &v, 4);
    else if (sz == 2) { u16 h = v; memcpy(p, &h, 2); }
    else *p = v;
}
u32 cpu_rd(CPU *c, u32 a, int sz) {
    if (a - c->rbase < c->rsize) return ld(c->ram + (a - c->rbase), sz);
    if (a - c->fbase < c->fsize) return ld(c->flash + (a - c->fbase), sz);
    if (a >= 0xE0000000 && a < 0xE0100000) return scs_rd(c, a, sz);
    return c->mmio_rd(c, a, sz);
}
void cpu_wr(CPU *c, u32 a, int sz, u32 v) {
    if (a - c->rbase < c->rsize) { st(c->ram + (a - c->rbase), sz, v); return; }
    if (a >= 0xE0000000 && a < 0xE0100000) { scs_wr(c, a, sz, v); return; }
    if (sz == 1) v &= 0xff; else if (sz == 2) v &= 0xffff;
    c->mmio_wr(c, a, sz, v);
}
static inline u32 RD(CPU *c, u32 a, int sz) {
    if (__builtin_expect((a & (sz - 1)) != 0, 0) && !c->v7) {
        cpu_halt(c, "unaligned read at %08x (pc %08x)", a, c->r[15]); return 0;
    }
    return cpu_rd(c, a, sz);
}
static inline void WR(CPU *c, u32 a, int sz, u32 v) {
    if (__builtin_expect((a & (sz - 1)) != 0, 0) && !c->v7) {
        cpu_halt(c, "unaligned write at %08x (pc %08x)", a, c->r[15]); return;
    }
    cpu_wr(c, a, sz, v);
}

/* ---------------- exceptions ---------------- */
u32 cpu_xpsr(CPU *c) {
    return c->n << 31 | c->z << 30 | c->c << 29 | c->v << 28 | c->q << 27 | (c->it & 3) << 25
        | 1u << 24 | c->ge << 16 | (c->it >> 2) << 10 | c->ipsr;
}
void cpu_set_xpsr(CPU *c, u32 x) {
    c->n = x >> 31; c->z = x >> 30 & 1; c->c = x >> 29 & 1; c->v = x >> 28 & 1; c->q = x >> 27 & 1;
    c->ge = x >> 16 & 15; c->it = (x >> 25 & 3) | (x >> 10 & 0x3f) << 2; c->ipsr = x & 0x1ff;
}
static int cur_prio(CPU *c) {
    int p = 256;
    for (int i = 0; i < c->nact; i++) { int q = c->act[i] == 3 ? -1 : c->prio[c->act[i]]; if (q < p) p = q; }
    if (c->basepri && (int)c->basepri < p) p = c->basepri;
    if (c->primask && p > 0) p = 0;
    if (c->faultmask) p = -1;
    return p;
}
static void exc_enter(CPU *c, int num) {
    u32 sp = c->r[13], al = (sp >> 2) & 1;
    u32 x = cpu_xpsr(c) | al << 9;
    sp = (sp - 32) & ~7u;
    u32 f[8] = { c->r[0], c->r[1], c->r[2], c->r[3], c->r[12], c->r[14], c->r[15], x };
    for (int i = 0; i < 8; i++) cpu_wr(c, sp + 4 * i, 4, f[i]);
    c->r[13] = sp;
    c->r[14] = c->ipsr ? 0xFFFFFFF1 : 0xFFFFFFF9;
    c->ipsr = num; c->it = 0; c->ex_valid = false;
    if (c->nact < 16) c->act[c->nact++] = num;
    u32 h = cpu_rd(c, c->vtor + 4 * num, 4);
    c->r[15] = h & ~1u;
    c->cyc += c->v7 ? 12 : 15;
    if (!(h & 1)) cpu_halt(c, "exception %d has no handler (%08x)", num, h);
}
static void exc_return(CPU *c, u32 lr) {
    if (lr != 0xFFFFFFF9 && lr != 0xFFFFFFF1) { cpu_halt(c, "exception return %08x not modelled", lr); return; }
    for (int i = c->nact - 1; i >= 0; i--)
        if (c->act[i] == (int)c->ipsr) { for (int j = i; j < c->nact - 1; j++) c->act[j] = c->act[j + 1]; c->nact--; break; }
    u32 sp = c->r[13], f[8];
    for (int i = 0; i < 8; i++) f[i] = cpu_rd(c, sp + 4 * i, 4);
    c->r[0] = f[0]; c->r[1] = f[1]; c->r[2] = f[2]; c->r[3] = f[3]; c->r[12] = f[4]; c->r[14] = f[5];
    c->r[15] = f[6] & ~1u;
    c->r[13] = (sp + 32) | (f[7] >> 9 & 1) << 2;
    cpu_set_xpsr(c, f[7]);
    if (lr == 0xFFFFFFF9) { c->ipsr = 0; }
    c->faultmask = 0; c->ex_valid = false;
    c->cyc += c->v7 ? 10 : 13;
    c->irq_check = true;
}
// Highest-priority pending exception that is allowed now; 0 = none
static int best_pending(CPU *c, int limit) {
    int best = 0, bp = limit;
    if (c->pend_svc && c->prio[11] < bp) { best = 11; bp = c->prio[11]; }
    if (c->pend_pendsv && c->prio[14] < bp) { best = 14; bp = c->prio[14]; }
    if (c->pend_systick && c->prio[15] < bp) { best = 15; bp = c->prio[15]; }
    for (int w = 0; w < 8; w++) {
        u32 p = (c->pend[w] | c->line[w]) & c->en[w];
        while (p) { int b = __builtin_ctz(p); p &= p - 1; int e = 16 + w * 32 + b;
                    if (c->prio[e] < bp) { best = e; bp = c->prio[e]; } }
    }
    return best;
}
static void take_irq(CPU *c) {
    c->irq_check = false;
    int e = best_pending(c, cur_prio(c));
    if (!e) return;
    if (e == 11) c->pend_svc = false; else if (e == 14) c->pend_pendsv = false;
    else if (e == 15) c->pend_systick = false;
    else c->pend[(e - 16) >> 5] &= ~(1u << ((e - 16) & 31));
    c->wfi = false;
    exc_enter(c, e);
    c->irq_check = true;
}
void cpu_reset(CPU *c, u32 vectors) {
    u64 cyc = c->cyc, insns = c->insns;
    memset(c->r, 0, sizeof c->r);
    c->n = c->z = c->c = c->v = c->q = c->ge = c->it = 0;
    c->primask = c->basepri = c->faultmask = c->ipsr = c->control = 0;
    c->cyc = cyc; c->insns = insns;
    for (int i = 0; i < EV_N; i++) c->ev[i] = NEVER;
    c->next_ev = NEVER; c->wfi = c->reset_req = c->ex_valid = false;
    memset(c->en, 0, sizeof c->en); memset(c->pend, 0, sizeof c->pend); memset(c->line, 0, sizeof c->line); memset(c->prio, 0, sizeof c->prio);
    c->pend_systick = c->pend_pendsv = c->pend_svc = false; c->nact = 0; c->irq_check = false;
    c->st_ctrl = c->st_load = 0; c->st_run = c->st_flag = false; c->dwt_ctrl = c->demcr = c->scr = c->ccr = 0;
    c->vtor = vectors;
    c->r[13] = cpu_rd(c, vectors, 4) & ~3u;
    c->r[15] = cpu_rd(c, vectors + 4, 4) & ~1u;
    c->r[14] = 0xFFFFFFFF;
}

/* ---------------- arithmetic helpers ---------------- */
static inline void NZ(CPU *c, u32 v) { c->n = v >> 31; c->z = v == 0; }
static inline u32 adc_(CPU *c, u32 a, u32 b, u32 ci, int s) {
    u64 t = (u64)a + b + ci; u32 r = (u32)t;
    if (s) { c->n = r >> 31; c->z = r == 0; c->c = t >> 32; c->v = (~(a ^ b) & (a ^ r)) >> 31; }
    return r;
}
static inline u32 lsl_c(u32 v, u32 n, u32 *co) {
    if (!n) return v;
    if (n > 32) { *co = 0; return 0; }
    *co = (v >> (32 - n)) & 1; return n == 32 ? 0 : v << n;
}
static inline u32 lsr_c(u32 v, u32 n, u32 *co) {
    if (!n) return v;
    if (n > 32) { *co = 0; return 0; }
    *co = (v >> (n - 1)) & 1; return n == 32 ? 0 : v >> n;
}
static inline u32 asr_c(u32 v, u32 n, u32 *co) {
    if (!n) return v;
    if (n >= 32) { *co = v >> 31; return (u32)((s32)v >> 31); }
    *co = (v >> (n - 1)) & 1; return (u32)((s32)v >> n);
}
static inline u32 ror_c(u32 v, u32 n, u32 *co) {
    if (!n) return v;
    n &= 31; if (n) v = v >> n | v << (32 - n);
    *co = v >> 31; return v;
}
static inline u32 shift_imm(CPU *c, u32 v, int type, u32 n, u32 *co) {
    switch (type) {
    case 0: return lsl_c(v, n, co);
    case 1: return lsr_c(v, n ? n : 32, co);
    case 2: return asr_c(v, n ? n : 32, co);
    default: if (n) return ror_c(v, n, co);
             { u32 r = v >> 1 | c->c << 31; *co = v & 1; return r; }
    }
}
static inline int cond_ok(CPU *c, int cc) {
    int r;
    switch (cc >> 1) {
    case 0: r = c->z; break;
    case 1: r = c->c; break;
    case 2: r = c->n; break;
    case 3: r = c->v; break;
    case 4: r = c->c && !c->z; break;
    case 5: r = c->n == c->v; break;
    case 6: r = !c->z && c->n == c->v; break;
    default: return 1;
    }
    return (cc & 1) ? !r : r;
}
static inline void bx(CPU *c, u32 a) {
    if (a >= 0xFFFFFFE0 && c->ipsr) { exc_return(c, a); return; }
    if (!(a & 1)) { cpu_halt(c, "branch to ARM state %08x (from %08x)", a, c->r[15]); return; }
    c->r[15] = a & ~1u; c->cyc += c->v7 ? 2 : 1;
}
static inline void br(CPU *c, u32 a) { c->r[15] = a & ~1u; c->cyc += c->v7 ? 2 : 1; }
static void undef(CPU *c, u32 pc, u32 op) { cpu_halt(c, "instruction %08x at %08x not modelled", op, pc); }

static u32 rd_special(CPU *c, int sysm) {
    switch (sysm) {
    case 0: case 1: case 2: case 3: { u32 x = cpu_xpsr(c) & 0xf80f0000;
        return (sysm & 1 ? c->ipsr : 0) | (sysm & 4 ? 0 : x); }
    case 5: return c->ipsr; case 6: return 0; case 7: return c->ipsr;
    case 8: return c->r[13]; case 9: return c->psp;
    case 16: return c->primask; case 17: case 18: return c->basepri; case 19: return c->faultmask; case 20: return c->control;
    }
    cpu_halt(c, "special register %d", sysm); return 0;
}
static void wr_special(CPU *c, int sysm, u32 v) {
    switch (sysm) {
    case 0: case 1: case 2: case 3: c->n = v >> 31; c->z = v >> 30 & 1; c->c = v >> 29 & 1; c->v = v >> 28 & 1; c->q = v >> 27 & 1; return;
    case 8: c->r[13] = v & ~3u; return; case 9: c->psp = v; return;
    case 16: c->primask = v & 1; c->irq_check = true; return;
    case 17: c->basepri = v & 0xff; c->irq_check = true; return;
    case 18: if ((v & 0xff) && ((v & 0xff) < c->basepri || !c->basepri)) c->basepri = v & 0xff; return;
    case 19: c->faultmask = v & 1; c->irq_check = true; return;
    case 20: if (v & 3) cpu_halt(c, "CONTROL=%x (process stack) not modelled", v); return;
    }
    cpu_halt(c, "special register %d written", sysm);
}

/* ---------------- 32-bit instructions ---------------- */
static inline u32 thumb_imm(u32 i12, u32 *co) {
    u32 b = i12 & 0xff;
    if (!(i12 >> 10)) switch (i12 >> 8 & 3) {
        case 0: return b; case 1: return b | b << 16; case 2: return b << 8 | b << 24; default: return b * 0x01010101u; }
    return ror_c(0x80 | (i12 & 0x7f), i12 >> 7, co);
}
static inline s32 sat(CPU *c, s64 v, s64 lo, s64 hi) { if (v < lo) { c->q = 1; return lo; } if (v > hi) { c->q = 1; return hi; } return v; }

static void dp(CPU *c, int op, int S, int rn, int rd, u32 b, u32 co, u32 pc, u32 raw) {
    u32 a = rn == 15 ? 0 : c->r[rn], r;
    switch (op) {
    case 0: r = a & b; if (rd == 15 && S) { NZ(c, r); c->c = co; return; } break;       // AND TST
    case 1: r = a & ~b; break;
    case 2: r = rn == 15 ? b : a | b; break;                                              // ORR MOV
    case 3: r = rn == 15 ? ~b : a | ~b; break;                                            // ORN MVN
    case 4: r = a ^ b; if (rd == 15 && S) { NZ(c, r); c->c = co; return; } break;       // EOR TEQ
    case 8: r = adc_(c, a, b, 0, S); if (rd != 15) c->r[rd] = r; else if (!S) undef(c, pc, raw); return;
    case 10: c->r[rd] = adc_(c, a, b, c->c, S); return;
    case 11: c->r[rd] = adc_(c, a, ~b, c->c, S); return;
    case 13: r = adc_(c, a, ~b, 1, S); if (rd != 15) c->r[rd] = r; else if (!S) undef(c, pc, raw); return;
    case 14: c->r[rd] = adc_(c, b, ~a, 1, S); return;
    default: undef(c, pc, raw); return;
    }
    if (rd == 15) { undef(c, pc, raw); return; }
    c->r[rd] = r;
    if (S) { NZ(c, r); c->c = co; }
}

static void exec32(CPU *c, u32 pc, u32 h1, u32 h2) {
    u32 raw = h1 << 16 | h2;
    int rn = h1 & 15, rd = h2 >> 8 & 15, rt = h2 >> 12, rm = h2 & 15;
    u32 op1 = h1 >> 11 & 3;
    if (op1 == 1) {
        if ((h1 & 0xfe40) == 0xe800) {              // LDM/STM
            int P = h1 >> 8 & 1, U = h1 >> 7 & 1, W = h1 >> 5 & 1, L = h1 >> 4 & 1;
            if (P == U) { undef(c, pc, raw); return; }
            u32 list = h2, cnt = __builtin_popcount(list), a = c->r[rn], base = a;
            if (P) a -= 4 * cnt;
            u32 nb = P ? a : base + 4 * cnt, npc = 0; int haspc = 0;
            c->cyc += cnt;
            for (int i = 0; i < 16; i++) if (list >> i & 1) {
                if (L) { u32 v = cpu_rd(c, a, 4); if (i == 15) { npc = v; haspc = 1; } else c->r[i] = v; }
                else cpu_wr(c, a, 4, c->r[i]);
                a += 4;
            }
            if (W && !(L && (list >> rn & 1))) c->r[rn] = nb;
            if (haspc) bx(c, npc);
            return;
        }
        if ((h1 & 0xfe40) == 0xe840) {              // dual, exclusive, table branch
            int P = h1 >> 8 & 1, U = h1 >> 7 & 1, W = h1 >> 5 & 1, L = h1 >> 4 & 1;
            if (P || W) {                           // LDRD/STRD
                u32 imm = (h2 & 0xff) << 2, b = rn == 15 ? (pc + 4) & ~3u : c->r[rn], o = U ? b + imm : b - imm, a = P ? o : b;
                c->cyc += 2;
                if (L) { u32 x = cpu_rd(c, a, 4), y = cpu_rd(c, a + 4, 4); if (W) c->r[rn] = o; c->r[rt] = x; c->r[rd] = y; }
                else { cpu_wr(c, a, 4, c->r[rt]); cpu_wr(c, a + 4, 4, c->r[rd]); if (W) c->r[rn] = o; }
                return;
            }
            int o3 = h2 >> 4 & 15;
            if (!U) {                               // LDREX/STREX
                u32 a = c->r[rn] + ((h2 & 0xff) << 2);
                c->cyc += 1;
                if (L) { c->r[rt] = cpu_rd(c, a, 4); c->ex_addr = a; c->ex_valid = true; }
                else if (c->ex_valid && c->ex_addr == a) { cpu_wr(c, a, 4, c->r[rt]); c->r[rd] = 0; c->ex_valid = false; }
                else c->r[rd] = 1;
                return;
            }
            if (L && (o3 == 0 || o3 == 1)) {        // TBB TBH
                u32 b = rn == 15 ? pc + 4 : c->r[rn];
                u32 v = o3 ? cpu_rd(c, b + 2 * c->r[rm], 2) : cpu_rd(c, b + c->r[rm], 1);
                br(c, pc + 4 + 2 * v); c->cyc += 1; return;
            }
            if (o3 == 4 || o3 == 5) {               // LDREXB/H STREXB/H
                int sz = o3 == 4 ? 1 : 2; u32 a = c->r[rn];
                c->cyc += 1;
                if (L) { c->r[rt] = cpu_rd(c, a, sz); c->ex_addr = a; c->ex_valid = true; }
                else if (c->ex_valid && c->ex_addr == a) { cpu_wr(c, a, sz, c->r[rt]); c->r[rm] = 0; c->ex_valid = false; }
                else c->r[rm] = 1;
                return;
            }
            undef(c, pc, raw); return;
        }
        if ((h1 & 0xfe00) == 0xea00) {              // data processing, shifted register
            int op = h1 >> 5 & 15, S = h1 >> 4 & 1, ty = h2 >> 4 & 3; u32 n = (h2 >> 12 & 7) << 2 | (h2 >> 6 & 3);
            if (op == 6) {                          // PKHBT/TB
                u32 dum = 0, m = c->r[rm];
                if (S || (ty & 1)) { undef(c, pc, raw); return; }
                m = ty ? asr_c(m, n ? n : 32, &dum) : lsl_c(m, n, &dum);
                c->r[rd] = ty ? (c->r[rn] & 0xffff0000) | (m & 0xffff) : (c->r[rn] & 0xffff) | (m & 0xffff0000);
                return;
            }
            u32 co = c->c, b = shift_imm(c, c->r[rm], ty, n, &co);
            dp(c, op, S, rn, rd, b, co, pc, raw); return;
        }
        undef(c, pc, raw); return;                  // coprocessor (floating point)
    }
    if (op1 == 2) {
        if (h2 & 0x8000) {                          // branches, misc control
            if ((h2 & 0x5000) == 0x1000 || (h2 & 0x5000) == 0x5000) {   // B.W T4 / BL
                u32 s = h1 >> 10 & 1, j1 = h2 >> 13 & 1, j2 = h2 >> 11 & 1;
                u32 i1 = !(j1 ^ s), i2 = !(j2 ^ s);
                s32 off = (s32)((s << 24 | i1 << 23 | i2 << 22 | (h1 & 0x3ff) << 12 | (h2 & 0x7ff) << 1) << 7) >> 7;
                if (h2 & 0x4000) c->r[14] = (pc + 4) | 1;
                br(c, pc + 4 + off); return;
            }
            if ((h2 & 0x5000) == 0x0000) {
                int cc = h1 >> 6 & 15;
                if (cc < 14) {                      // B<c>.W T3
                    if (!cond_ok(c, cc)) return;
                    u32 s = h1 >> 10 & 1, j1 = h2 >> 13 & 1, j2 = h2 >> 11 & 1;
                    s32 off = (s32)((s << 20 | j2 << 19 | j1 << 18 | (h1 & 0x3f) << 12 | (h2 & 0x7ff) << 1) << 11) >> 11;
                    br(c, pc + 4 + off); return;
                }
                if ((h1 & 0xffe0) == 0xf380) { wr_special(c, h2 & 0xff, c->r[rn]); c->cyc++; return; }
                if ((h1 & 0xffff) == 0xf3ef) { c->r[rd] = rd_special(c, h2 & 0xff); c->cyc++; return; }
                if (h1 == 0xf3bf) { if ((h2 >> 4 & 15) == 2) c->ex_valid = false; return; }   // CLREX DSB DMB ISB
                if (h1 == 0xf3af) return;           // hints
            }
            undef(c, pc, raw); return;
        }
        if (!(h1 & 0x200)) {                        // modified immediate
            u32 co = c->c, b = thumb_imm((h1 >> 10 & 1) << 11 | (h2 >> 12 & 7) << 8 | (h2 & 0xff), &co);
            dp(c, h1 >> 5 & 15, h1 >> 4 & 1, rn, rd, b, co, pc, raw); return;
        }
        u32 imm12 = (h1 >> 10 & 1) << 11 | (h2 >> 12 & 7) << 8 | (h2 & 0xff);
        u32 sh = (h2 >> 12 & 7) << 2 | (h2 >> 6 & 3), wd = h2 & 31;
        switch (h1 >> 4 & 31) {
        case 0: c->r[rd] = (rn == 15 ? (pc + 4) & ~3u : c->r[rn]) + imm12; return;
        case 10: c->r[rd] = (rn == 15 ? (pc + 4) & ~3u : c->r[rn]) - imm12; return;
        case 4: c->r[rd] = (h1 & 15) << 12 | imm12; return;                          // MOVW
        case 12: c->r[rd] = (c->r[rd] & 0xffff) | ((h1 & 15) << 12 | imm12) << 16; return; // MOVT
        case 16: case 18: {                                                           // SSAT
            u32 d = 0; s32 v = (h1 >> 4 & 2) ? (s32)asr_c(c->r[rn], sh, &d) : (s32)(c->r[rn] << sh);
            if ((h1 >> 4 & 2) && !sh) { undef(c, pc, raw); return; }
            c->r[rd] = sat(c, v, -(1ll << wd), (1ll << wd) - 1); return; }
        case 24: case 26: {                                                           // USAT
            u32 d = 0; s32 v = (h1 >> 4 & 2) ? (s32)asr_c(c->r[rn], sh, &d) : (s32)(c->r[rn] << sh);
            if ((h1 >> 4 & 2) && !sh) { undef(c, pc, raw); return; }
            c->r[rd] = sat(c, v, 0, (1ll << wd) - 1); return; }
        case 20: c->r[rd] = (u32)((s32)(c->r[rn] << (31 - wd - sh)) >> (31 - wd)); return;   // SBFX
        case 28: c->r[rd] = wd == 31 ? c->r[rn] >> sh : (c->r[rn] >> sh) & ((1u << (wd + 1)) - 1); return; // UBFX
        case 22: { u32 w = wd - sh + 1, m = (w >= 32 ? ~0u : (1u << w) - 1) << sh;   // BFI BFC
            c->r[rd] = (c->r[rd] & ~m) | (rn == 15 ? 0 : (c->r[rn] << sh) & m); return; }
        }
        undef(c, pc, raw); return;
    }
    // op1 == 3
    if ((h1 & 0xfe00) == 0xf800) {                  // load/store single
        int sz = 1 << (h1 >> 5 & 3), L = h1 >> 4 & 1, sg = h1 >> 8 & 1; u32 a;
        if (sz == 8 || (sg && !L) || (rn != 15 && !(h1 & 0x80) && (h2 & 0xd00) == 0x800)) { undef(c, pc, raw); return; }
        c->cyc += 1;
        if (rn == 15 && L) a = ((pc + 4) & ~3u) + ((h1 & 0x80) ? (h2 & 0xfff) : -(h2 & 0xfff));
        else if (h1 & 0x80) a = c->r[rn] + (h2 & 0xfff);
        else if (h2 & 0x800) {
            u32 imm = h2 & 0xff, o = (h2 & 0x200) ? c->r[rn] + imm : c->r[rn] - imm;
            a = (h2 & 0x400) ? o : c->r[rn];
            if (h2 & 0x100) {                       // write back
                if (L) { u32 v = cpu_rd(c, a, sz); c->r[rn] = o;
                    if (sg) v = sz == 1 ? (u32)(s32)(int8_t)v : (u32)(s32)(int16_t)v;
                    if (rt == 15) { c->cyc++; bx(c, v); } else c->r[rt] = v; }
                else { u32 v = c->r[rt]; c->r[rn] = o; cpu_wr(c, a, sz, v); }
                return;
            }
        } else if (!(h2 & 0x7c0)) a = c->r[rn] + (c->r[rm] << (h2 >> 4 & 3));
        else { undef(c, pc, raw); return; }
        if (L) {
            if (rt == 15 && sz != 4) return;        // PLD, PLI
            u32 v = cpu_rd(c, a, sz);
            if (sg) v = sz == 1 ? (u32)(s32)(int8_t)v : (u32)(s32)(int16_t)v;
            if (rt == 15) { c->cyc++; bx(c, v); } else c->r[rt] = v;
        } else cpu_wr(c, a, sz, c->r[rt]);
        return;
    }
    if ((h1 & 0xff00) == 0xfa00) {
        if ((h2 & 0xf000) != 0xf000) { undef(c, pc, raw); return; }
        if (!(h1 & 0x80)) {
            if (!(h2 & 0x80)) {                     // register shifts
                if (h2 & 0x70) { undef(c, pc, raw); return; }
                u32 n = c->r[rm] & 0xff, co = c->c, v = c->r[rn];
                switch (h1 >> 5 & 3) { case 0: v = lsl_c(v, n, &co); break; case 1: v = lsr_c(v, n, &co); break;
                    case 2: v = asr_c(v, n, &co); break; default: v = ror_c(v, n, &co); }
                c->r[rd] = v; if (h1 & 0x10) { NZ(c, v); c->c = co; } return;
            }
            u32 d = 0, v = ror_c(c->r[rm], (h2 >> 4 & 3) * 8, &d), a = rn == 15 ? 0 : c->r[rn];  // extends
            switch (h1 >> 4 & 7) {
            case 0: c->r[rd] = a + (u32)(s32)(int16_t)v; return;
            case 1: c->r[rd] = a + (u16)v; return;
            case 4: c->r[rd] = a + (u32)(s32)(int8_t)v; return;
            case 5: c->r[rd] = a + (u8)v; return;
            case 3: c->r[rd] = (((a & 0xffff) + (v & 0xff)) & 0xffff) | (((a >> 16) + (v >> 16 & 0xff)) << 16); return; // UXTAB16
            }
            undef(c, pc, raw); return;
        }
        if ((h1 & 0x70) == 0 && (h2 & 0xf0) == 0x40) {      // UADD8
            u32 r = 0, a = c->r[rn], b = c->r[rm]; c->ge = 0;
            for (int i = 0; i < 4; i++) { u32 x = (a >> 8 * i & 0xff) + (b >> 8 * i & 0xff); r |= (x & 0xff) << 8 * i; c->ge |= (x >> 8) << i; }
            c->r[rd] = r; return;
        }
        if ((h2 & 0xc0) == 0x80) {
            u32 m = c->r[rm]; int o = h2 >> 4 & 3;
            switch (h1 >> 4 & 7) {
            case 1: if (o == 0) c->r[rd] = __builtin_bswap32(m);
                    else if (o == 1) c->r[rd] = (m >> 8 & 0x00ff00ff) | (m & 0x00ff00ff) << 8;
                    else if (o == 2) { u32 r = 0; for (int i = 0; i < 32; i++) r |= (m >> i & 1) << (31 - i); c->r[rd] = r; }
                    else c->r[rd] = (u32)(s32)(int16_t)__builtin_bswap16(m);
                    return;
            case 3: if (o == 0) { c->r[rd] = m ? __builtin_clz(m) : 32; return; } break;
            case 2: if (o == 0) { u32 r = 0, a = c->r[rn]; for (int i = 0; i < 4; i++) r |= ((c->ge >> i & 1 ? a : m) >> (8 * i) & 0xff) << (8 * i); c->r[rd] = r; return; } break;
            case 0: { s32 a = c->r[rn], b = m; s64 x = o >= 1 && (o & 1) ? sat(c, 2ll * a, INT32_MIN, INT32_MAX) : a;  // QADD family
                    if (o == 0 || o == 1) c->r[rd] = sat(c, (s64)b + x, INT32_MIN, INT32_MAX);
                    else c->r[rd] = sat(c, (s64)b - (o == 3 ? sat(c, 2ll * a, INT32_MIN, INT32_MAX) : a), INT32_MIN, INT32_MAX);
                    return; }
            }
        }
        undef(c, pc, raw); return;
    }
    if ((h1 & 0xff80) == 0xfb00) {                  // multiplies
        int ra = h2 >> 12, o2 = h2 >> 4 & 15; u32 a = c->r[rn], b = c->r[rm];
        c->cyc += 1;
        switch (h1 >> 4 & 7) {
        case 0: if (o2 == 0) { c->r[rd] = a * b + (ra == 15 ? 0 : c->r[ra]); return; }
                if (o2 == 1) { c->r[rd] = c->r[ra] - a * b; return; } break;
        case 1: if (o2 < 4) { s32 x = (int16_t)(o2 & 2 ? a >> 16 : a), y = (int16_t)(o2 & 1 ? b >> 16 : b), p = x * y;
                    if (ra == 15) c->r[rd] = p;
                    else { s64 t = (s64)p + (s32)c->r[ra]; if (t != (s32)t) c->q = 1; c->r[rd] = (u32)t; } return; } break;
        case 2: if (o2 < 2) { s32 lo1 = (int16_t)a, hi1 = (s32)a >> 16, lo2 = (int16_t)(o2 ? b >> 16 : b), hi2 = o2 ? (int16_t)b : (s32)b >> 16;
                    s64 t = (s64)lo1 * lo2 + (s64)hi1 * hi2 + (ra == 15 ? 0 : (s32)c->r[ra]); if (t != (s32)t) c->q = 1; c->r[rd] = (u32)t; return; } break;
        case 3: if (o2 < 2) { s64 t = ((s64)(s32)a * (int16_t)(o2 ? b >> 16 : b)) >> 16; if (ra != 15) { t += (s32)c->r[ra]; if (t != (s32)t) c->q = 1; } c->r[rd] = (u32)t; return; } break;
        case 5: if (o2 < 2) { s64 t = (s64)(s32)a * (s32)b; if (ra != 15) t += (s64)((u64)c->r[ra] << 32); if (o2) t += 0x80000000ll; c->r[rd] = (u64)t >> 32; return; } break;
        }
        undef(c, pc, raw); return;
    }
    if ((h1 & 0xff80) == 0xfb80) {                  // long multiplies, divides
        int lo = h2 >> 12, o2 = h2 >> 4 & 15; u32 a = c->r[rn], b = c->r[rm]; u64 acc = (u64)c->r[rd] << 32 | c->r[lo], t;
        c->cyc += 2;
        switch (h1 >> 4 & 7) {
        case 0: if (o2) break; t = (u64)((s64)(s32)a * (s32)b); goto lng;
        case 2: if (o2) break; t = (u64)a * b; goto lng;
        case 4: if (o2 == 0) { t = acc + (u64)((s64)(s32)a * (s32)b); goto lng; }
                if ((o2 & 12) == 8) { t = acc + (u64)(s64)((int16_t)(o2 & 2 ? a >> 16 : a) * (int16_t)(o2 & 1 ? b >> 16 : b)); goto lng; } break;
        case 6: if (o2 == 0) { t = acc + (u64)a * b; goto lng; }
                if (o2 == 6) { t = (u64)a * b + c->r[rd] + c->r[lo]; goto lng; } break;
        case 1: if (o2 != 15) break; c->cyc += 4; c->r[rd] = b ? (a == 0x80000000u && b == ~0u ? a : (u32)((s32)a / (s32)b)) : 0; return;
        case 3: if (o2 != 15) break; c->cyc += 4; c->r[rd] = b ? a / b : 0; return;
        }
        undef(c, pc, raw); return;
    lng: c->r[lo] = (u32)t; c->r[rd] = t >> 32; return;
    }
    undef(c, pc, raw);
}

/* ---------------- 16-bit instructions ---------------- */
static void exec16(CPU *c, u32 pc, u32 op, int S) {     // S: this instruction sets flags (not in an IT block)
    u32 *r = c->r; int d = op & 7, n = op >> 3 & 7, m = op >> 6 & 7, t = op >> 8 & 7;
    switch (op >> 11) {
    case 0: case 1: case 2: { u32 co = c->c, i = op >> 6 & 31, v = r[n];
        if ((op >> 11) == 0) v = lsl_c(v, i, &co); else v = shift_imm(c, v, op >> 11, i, &co);
        r[d] = v; if (S) { NZ(c, v); c->c = co; } return; }
    case 3: { u32 b = (op & 0x400) ? (u32)m : r[m]; r[d] = (op & 0x200) ? adc_(c, r[n], ~b, 1, S) : adc_(c, r[n], b, 0, S); return; }
    case 4: r[t] = op & 0xff; if (S) NZ(c, r[t]); return;
    case 5: adc_(c, r[t], ~(op & 0xff), 1, 1); return;
    case 6: r[t] = adc_(c, r[t], op & 0xff, 0, S); return;
    case 7: r[t] = adc_(c, r[t], ~(op & 0xff), 1, S); return;
    case 8:
        if (!(op & 0x400)) {
            u32 a = r[d], b = r[n], co = c->c, v;
            switch (op >> 6 & 15) {
            case 0: v = a & b; break; case 1: v = a ^ b; break;
            case 2: v = lsl_c(a, b & 0xff, &co); goto sh; case 3: v = lsr_c(a, b & 0xff, &co); goto sh;
            case 4: v = asr_c(a, b & 0xff, &co); goto sh;
            case 5: r[d] = adc_(c, a, b, c->c, S); return; case 6: r[d] = adc_(c, a, ~b, c->c, S); return;
            case 7: v = ror_c(a, b & 0xff, &co); goto sh;
            case 8: NZ(c, a & b); return; case 9: r[d] = adc_(c, ~b, 0, 1, S); return;
            case 10: adc_(c, a, ~b, 1, 1); return; case 11: adc_(c, a, b, 0, 1); return;
            case 12: v = a | b; break; case 13: v = a * b; break; case 14: v = a & ~b; break; default: v = ~b; break;
            }
            r[d] = v; if (S) NZ(c, v); return;
        sh: r[d] = v; if (S) { NZ(c, v); c->c = co; } return;
        } else {
            int rd = (op & 7) | (op >> 4 & 8), rm = op >> 3 & 15; u32 b = rm == 15 ? pc + 4 : r[rm];
            switch (op >> 8 & 3) {
            case 0: { u32 v = (rd == 15 ? pc + 4 : r[rd]) + b; if (rd == 15) br(c, v); else r[rd] = rd == 13 ? v & ~3u : v; return; }
            case 1: adc_(c, rd == 15 ? pc + 4 : r[rd], ~b, 1, 1); return;
            case 2: if (rd == 15) br(c, b); else r[rd] = rd == 13 ? b & ~3u : b; return;
            default: if (op & 0x80) { u32 ret = (pc + 2) | 1; r[14] = ret; } bx(c, b); return;
            }
        }
    case 9: c->cyc++; r[t] = RD(c, ((pc + 4) & ~3u) + ((op & 0xff) << 2), 4); return;
    case 10: case 11: { u32 a = r[n] + r[m]; c->cyc++;
        switch (op >> 9 & 7) { case 0: WR(c, a, 4, r[d]); return; case 1: WR(c, a, 2, r[d]); return; case 2: WR(c, a, 1, r[d]); return;
            case 3: r[d] = (u32)(s32)(int8_t)RD(c, a, 1); return; case 4: r[d] = RD(c, a, 4); return; case 5: r[d] = RD(c, a, 2); return;
            case 6: r[d] = RD(c, a, 1); return; default: r[d] = (u32)(s32)(int16_t)RD(c, a, 2); return; } }
    case 12: c->cyc++; WR(c, r[n] + (op >> 6 & 31) * 4, 4, r[d]); return;
    case 13: c->cyc++; r[d] = RD(c, r[n] + (op >> 6 & 31) * 4, 4); return;
    case 14: c->cyc++; WR(c, r[n] + (op >> 6 & 31), 1, r[d]); return;
    case 15: c->cyc++; r[d] = RD(c, r[n] + (op >> 6 & 31), 1); return;
    case 16: c->cyc++; WR(c, r[n] + (op >> 6 & 31) * 2, 2, r[d]); return;
    case 17: c->cyc++; r[d] = RD(c, r[n] + (op >> 6 & 31) * 2, 2); return;
    case 18: c->cyc++; WR(c, r[13] + (op & 0xff) * 4, 4, r[t]); return;
    case 19: c->cyc++; r[t] = RD(c, r[13] + (op & 0xff) * 4, 4); return;
    case 20: r[t] = ((pc + 4) & ~3u) + (op & 0xff) * 4; return;
    case 21: r[t] = r[13] + (op & 0xff) * 4; return;
    case 22: case 23:
        if ((op & 0xff00) == 0xb000) { r[13] += (op & 0x80) ? -((op & 0x7f) << 2) : (op & 0x7f) << 2; return; }
        if ((op & 0xf500) == 0xb100) { if (((r[d] == 0) ? 1 : 0) != (int)(op >> 11 & 1)) br(c, pc + 4 + ((op >> 3 & 31) << 1 | (op >> 9 & 1) << 6)); return; }
        if ((op & 0xff00) == 0xb200) switch (op >> 6 & 3) { case 0: r[d] = (u32)(s32)(int16_t)r[n]; return; case 1: r[d] = (u32)(s32)(int8_t)r[n]; return;
            case 2: r[d] = (u16)r[n]; return; default: r[d] = (u8)r[n]; return; }
        if ((op & 0xfe00) == 0xb400) { u32 l = (op & 0xff) | (op & 0x100) << 6, a = r[13] - 4 * __builtin_popcount(l); r[13] = a;
            for (int i = 0; i < 15; i++) if (l >> i & 1) { cpu_wr(c, a, 4, r[i]); a += 4; c->cyc++; } return; }
        if ((op & 0xfe00) == 0xbc00) { u32 a = r[13]; for (int i = 0; i < 8; i++) if (op >> i & 1) { r[i] = cpu_rd(c, a, 4); a += 4; c->cyc++; }
            if (op & 0x100) { u32 v = cpu_rd(c, a, 4); a += 4; c->cyc++; r[13] = a; bx(c, v); } else r[13] = a; return; }
        if ((op & 0xffe8) == 0xb660) { if (op & 2) { c->primask = op >> 4 & 1; c->irq_delay = !c->primask; } if (op & 1) c->faultmask = op >> 4 & 1; c->irq_check = true; return; }
        if ((op & 0xff00) == 0xba00) switch (op >> 6 & 3) { case 0: r[d] = __builtin_bswap32(r[n]); return;
            case 1: r[d] = (r[n] >> 8 & 0x00ff00ff) | (r[n] & 0x00ff00ff) << 8; return; case 3: r[d] = (u32)(s32)(int16_t)__builtin_bswap16(r[n]); return; }
        if ((op & 0xff00) == 0xbf00) {
            if (op & 15) { if (!c->v7) { undef(c, pc, op); return; } c->it = op & 0xff; return; }
            if ((op >> 4 & 15) == 3) { if (!best_pending(c, c->nact ? cur_prio(c) : 256)) c->wfi = true; }   // WFI
            return;
        }
        if ((op & 0xff00) == 0xbe00) { cpu_halt(c, "breakpoint %d at %08x", op & 0xff, pc); return; }
        undef(c, pc, op); return;
    case 24: case 25: { u32 a = r[t]; int L = op >> 11 & 1; for (int i = 0; i < 8; i++) if (op >> i & 1) { if (L) r[i] = cpu_rd(c, a, 4); else cpu_wr(c, a, 4, r[i]); a += 4; c->cyc++; }
        if (!(L && (op >> t & 1))) r[t] = a; return; }
    case 26: case 27: { int cc = op >> 8 & 15;
        if (cc == 15) { c->pend_svc = true; c->irq_check = true; return; }
        if (cc == 14) { undef(c, pc, op); return; }
        if (cond_ok(c, cc)) br(c, pc + 4 + ((s32)(int8_t)op) * 2);
        return; }
    case 28: br(c, pc + 4 + ((s32)(op << 21) >> 20)); return;
    }
    undef(c, pc, op);
}

static inline u32 fetch(CPU *c, u32 a) {
    if (a - c->fbase < c->fsize) { u16 v; memcpy(&v, c->flash + (a - c->fbase), 2); return v; }
    if (a - c->rbase < c->rsize) { u16 v; memcpy(&v, c->ram + (a - c->rbase), 2); return v; }
    cpu_halt(c, "instruction fetch from %08x", a); return 0xbf00;
}
static inline void step(CPU *c) {
    u32 pc = c->r[15];
    if (__builtin_expect(pc < 0x4000 && c->rom_call, 0)) { if (!c->rom_call(c, pc)) cpu_halt(c, "ROM call %08x not modelled", pc); c->cyc += 20; return; }
    u32 h = fetch(c, pc);
    int it = c->it, run = 1;
    if (it) {
        run = cond_ok(c, it >> 4);
        c->it = (it & 7) ? (it & 0xe0) | (it << 1 & 0x1f) : 0;
    }
    c->cyc++; c->insns++;
    if ((h >> 11) >= 0x1d) {
        u32 h2 = fetch(c, pc + 2);
        c->r[15] = pc + 4;
        if (run) exec32(c, pc, h, h2);
    } else {
        c->r[15] = pc + 2;
        if (run) exec16(c, pc, h, !it);
    }
}
int cpu_step(CPU *c) { step(c); return !c->halted; }

void cpu_run(CPU *c, u64 until) {
    while (c->cyc < until && !cpu_stop) {
        if (__builtin_expect(c->cyc >= c->next_ev, 0)) {
            for (int i = 0; i < EV_N; i++) if (c->ev[i] <= c->cyc) {
                u64 at = c->ev[i];
                c->ev[i] = NEVER;
                if (i == EV_SYSTICK) {
                    c->st_flag = true;
                    if (c->st_ctrl & 2) { c->pend_systick = true; c->irq_check = true; }
                    if (c->st_load) { c->st_start = at; c->st_reload = c->st_load; c->ev[i] = at + c->st_load + 1; }
                    else c->st_run = false;
                } else c->on_event(c, i);
            }
            recalc(c);
            if (c->halted) return;
        }
        if (c->irq_delay) c->irq_delay = false;     // "cpsie i; wfi": the WFI still sees the pending interrupt
        else if (c->irq_check) {
            if (c->wfi && best_pending(c, 256)) c->wfi = false;     // WFI wakes even when masked
            take_irq(c);
        }
        if (c->wfi) {
            u64 t = c->next_ev < until ? c->next_ev : until;
            if (t > c->cyc) c->cyc = t;
            continue;
        }
        step(c);
        if (__builtin_expect(c->halted, 0)) return;
    }
}
