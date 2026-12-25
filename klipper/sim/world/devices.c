// The machine around the boards: motors with their drivers, axes, end switches, probes, heaters,
// thermistors, fans, lights. Everything here is driven by pin levels, never by what the host says.
// The numbers come from the machine file; sim/physics.py explains them.
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "world.h"
#define N(a) (int)(sizeof(a) / sizeof(a)[0])
enum { AX_X, AX_Y, AX_Z, AX_E, NAX };
static const char *axn[] = { "x", "y", "z", "e" };

/* ---------------- axes ---------------- */
typedef struct { double pos, lo, hi, last_pos, moved_at, over; bool used, moving, hit; int hitdir; double hit_start, travel, vmax, at_event, v_t, v_pos; } Axis;
static Axis ax[NAX]; static int corexy;
static struct { double x, y, z, dz; } piv[4]; static int npiv;      // Z motors: where they lift and how high they are
static struct { double x0, x1, y0, y1; double crash, worst; bool on; } bed = { -1e9, 1e9, -1e9, 1e9, 0, 0, false };
static double plane_at(double x, double y) {        // height of the nozzle above the bed at a place (three lead screws tilt the bed, four belts the gantry)
    if (npiv == 4) {                                // a gantry on four belts: corners in the order front left, back left, back right, front right
        double u = (x - piv[0].x) / (piv[2].x - piv[0].x), v = (y - piv[0].y) / (piv[2].y - piv[0].y);
        return (1 - u) * ((1 - v) * piv[0].z + v * piv[1].z) + u * (v * piv[2].z + (1 - v) * piv[3].z); }
    if (npiv < 3) return npiv ? piv[0].z : ax[AX_Z].pos;
    double x1 = piv[0].x, y1 = piv[0].y, x2 = piv[1].x, y2 = piv[1].y, x3 = piv[2].x, y3 = piv[2].y, d = (y2 - y3) * (x1 - x3) + (x3 - x2) * (y1 - y3);
    double a = ((y2 - y3) * (x - x3) + (x3 - x2) * (y - y3)) / d, b = ((y3 - y1) * (x - x3) + (x1 - x3) * (y - y3)) / d;
    return a * piv[0].z + b * piv[1].z + (1 - a - b) * piv[2].z;
}
static double gap(void) { return plane_at(ax[AX_X].pos, ax[AX_Y].pos); }
static double cyc_s(MCU *m, u64 c) { return (double)c / m->hz; }

/* ---------------- motors and drivers ---------------- */
typedef struct Motor {
    char name[24]; MCU *m; int role, plus, drv, addr, sel; double mm256, rsense, imax; // role: 0 x 1 y 2 a 3 b 4 e 5+ z motor
    int step, dir, en, mode_ms; bool en_float; s64 steps, lost_off; double lost, pos;
    bool stalled; double stall_t, last_step, on_since; bool energised; int mscnt; int diag;
    u32 reg[128]; int ifcnt; bool wrote_any; double irms;
    int cs, cspin; u32 shreg, resp; int shbits; u64 sh64;     // TMC2660, TMC5160
    double period;
} Motor;
static Motor mot[16]; static int nmot;
enum { D_NONE, D_2209, D_2660, D_5160 };

static bool drv_on(Motor *o) {
    if (o->en) return false;                    // ENN is active low
    if (o->drv == D_2209 || o->drv == D_5160) return (o->reg[0x6c] & 15) != 0;
    if (o->drv == D_2660) return (o->reg[4] & 15) != 0;
    return true;
}
static double drv_current(Motor *o) {           // run current, A rms, as the driver's data sheet computes it
    if (o->drv == D_2209) { int irun = o->reg[0x10] >> 8 & 31, vs = o->reg[0x6c] >> 17 & 1; return (irun + 1) / 32.0 * (vs ? .180 : .320) / (o->rsense + .020) / M_SQRT2; }
    if (o->drv == D_2660) { int cs = o->reg[6] & 31, vs = o->reg[7] >> 6 & 1; return (cs + 1) / 32.0 * (vs ? .165 : .310) / o->rsense / M_SQRT2; }
    if (o->drv == D_5160) { int gs = o->reg[0x0b] & 255, irun = o->reg[0x10] >> 8 & 31; return (gs ? gs : 256) / 256.0 * (irun + 1) / 32.0 * .325 / o->rsense / M_SQRT2; }
    return 0;
}
static void motor_state(Motor *o) {
    bool on = drv_on(o); double i = on ? drv_current(o) : 0;
    if (on == o->energised && fabs(i - o->irms) < 0.01) return;
    o->energised = on; o->irms = i;
    ev_open("motor"); ev_str("motor", o->name); ev_num("on", on); if (o->drv) ev_num("amps_rms", i); ev_close();
    if (on && o->imax > 0 && i > o->imax * 1.001) { char b[160]; snprintf(b, sizeof b, "%s gets %.2f A rms, its rating is %.2f A rms", o->name, i, o->imax); ev_fault_now("current", b); }
}
static void axis_touch(int a, double t) { ax[a].moved_at = t; ax[a].moving = true; }
static bool axis_move(int a, double d, double t) {  // true if the axis ran against its end and the motor lost this step
    Axis *x = &ax[a]; double p = x->pos + d;
    if (p < x->lo || p > x->hi) {
        int dir = d > 0 ? 1 : -1; x->over += fabs(d);
        if (!x->hit || x->hitdir != dir) { x->hit = true; x->hitdir = dir; x->hit_start = x->over - fabs(d); 
            ev_open("axis"); ev_str("axis", axn[a]); ev_num("pos", x->pos); ev_str("state", "against the frame"); ev_num("end", dir); ev_close(); }
        axis_touch(a, t); return true;
    }
    x->pos = p; x->travel += fabs(d); if (x->hit && x->over && ((d > 0) != (x->hitdir > 0))) {
        x->hit = false; ev_open("axis"); ev_str("axis", axn[a]); ev_num("pos", x->pos); ev_str("state", "off the frame"); ev_num("lost_mm", x->over - x->hit_start); ev_close(); }
    axis_touch(a, t); return false;
}
static void motor_move(Motor *o, double d, double t) {
    bool st = false;
    o->pos += d;
    switch (o->role) {
    case 0: st = axis_move(AX_X, d, t); break;
    case 1: st = axis_move(AX_Y, d, t); break;
    case 2: st = axis_move(AX_X, d / 2, t); if (axis_move(AX_Y, d / 2, t)) st = true; break;
    case 3: st = axis_move(AX_X, d / 2, t); if (axis_move(AX_Y, -d / 2, t)) st = true; break;
    case 4: axis_move(AX_E, d, t); break;
    default: {
        int k = o->role - 5; double z = piv[k].z + d;
        if (z < ax[AX_Z].lo || z > ax[AX_Z].hi) { st = true; ax[AX_Z].over += fabs(d) / npiv;
            if (!ax[AX_Z].hit) { ax[AX_Z].hit = true; ax[AX_Z].hitdir = d > 0 ? 1 : -1; ax[AX_Z].hit_start = ax[AX_Z].over;
                ev_open("axis"); ev_str("axis", "z"); ev_num("pos", piv[k].z); ev_str("state", "against the frame"); ev_num("end", d > 0 ? 1 : -1); ev_close(); } }
        else { piv[k].z = z; if (ax[AX_Z].hit && (d > 0) != (ax[AX_Z].hitdir > 0)) { ax[AX_Z].hit = false; ev_open("axis"); ev_str("axis", "z"); ev_num("pos", z); ev_str("state", "off the frame"); ev_num("lost_mm", ax[AX_Z].over - ax[AX_Z].hit_start); ev_close(); } }
        double s = 0; for (int i = 0; i < npiv; i++) s += piv[i].z; ax[AX_Z].travel += fabs(s / npiv - ax[AX_Z].pos); ax[AX_Z].pos = s / npiv; axis_touch(AX_Z, t);
    } }
    if (st) { o->lost += fabs(d); o->stalled = true; o->stall_t = t; } else o->stalled = false;
    if (bed.on && (o->role != 4)) {
        double g = gap(), X = ax[AX_X].pos, Y = ax[AX_Y].pos;
        if (g < bed.worst - 0.05 && X >= bed.x0 && X <= bed.x1 && Y >= bed.y0 && Y <= bed.y1) {
            if (bed.worst > -0.02) { char b[120]; snprintf(b, sizeof b, "nozzle pressed into the bed at X%.1f Y%.1f", X, Y); ev_fault_now("nozzle-bed", b); }
            bed.worst = g;
        }
    }
}
static int drv_mres(Motor *o) { // 1/256 steps per step pulse
    if (o->drv == D_2209) return o->reg[0] & 0x80 ? 1 << (o->reg[0x6c] >> 24 & 15) : (int[]){ 32, 8, 4, 16 }[o->addr & 3];   // without the register: from the MS1/MS2 pins
    if (o->drv == D_2660) return 1 << (o->reg[0] & 15);     // MRES 0 = 256 microsteps, 8 = full steps
    if (o->drv == D_5160) return 1 << (o->reg[0x6c] >> 24 & 15);
    return o->mode_ms;
}
static void on_step(void *dev, int id, int lvl, u64 cyc) {
    Motor *o = dev; (void)id; bool rise = lvl && !o->step; if (lvl == o->step) return; o->step = lvl;
    bool both = ((o->drv == D_2209 || o->drv == D_5160) && o->reg[0x6c] >> 29 & 1) || (o->drv == D_2660 && o->reg[0] >> 8 & 1);
    if (!rise && !both) return;
    double t = cyc_s(o->m, cyc); o->period = t - o->last_step; o->last_step = t;
    int u = drv_mres(o); bool plus = o->dir == o->plus; if ((o->drv == D_2209 && o->reg[0] & 8) || (o->drv == D_5160 && o->reg[0] & 16)) plus = !plus;
    if (!drv_on(o)) { o->lost_off++; return; }
    o->steps += plus ? u : -u; o->mscnt = (o->mscnt + (plus ? u : 1024 - u)) & 1023;
    motor_move(o, (plus ? u : -u) * o->mm256, t);
}
static void on_dir(void *dev, int id, int lvl, u64 cyc) { (void)id; (void)cyc; ((Motor *)dev)->dir = lvl; }
static void on_en(void *dev, int id, int lvl, u64 cyc) { (void)id; (void)cyc; Motor *o = dev; if (o->en == lvl) return; o->en = lvl; motor_state(o); }

/* TMC2209 over its one-wire UART. Bits are taken from the edges of the TX pin. */
typedef struct { MCU *m; int tx, rx; int lvl; u64 edge[128]; int ne; u8 reply[8]; double bit; u64 rstart; bool replying; int ignored; } Uart;
static Uart uarts[8]; static int nuart;
static u8 crc8(const u8 *d, int n) { u8 c = 0; for (int i = 0; i < n; i++) { u8 b = d[i]; for (int k = 0; k < 8; k++) { c = (c >> 7 ^ (b & 1)) ? (u8)(c << 1 ^ 7) : (u8)(c << 1); b >>= 1; } } return c; }
static bool diag2209(Motor *o) {
    if (!drv_on(o) || o->reg[0] & 4) return false;          // StallGuard4 only works in StealthChop
    double now = cyc_s(o->m, o->m->c.cyc); if (now - o->last_step > 0.05) return false;
    double tstep = o->period * 12e6 / drv_mres(o);      // the driver counts its own 12 MHz clock per 1/256 step
    if (tstep > (o->reg[0x14] & 0xfffff)) return false;
    int sg = o->stalled ? 0 : 300;                         // 300: assumed reading of a freely turning motor
    return sg <= 2 * (int)(o->reg[0x40] & 255);
}
static u32 rd2209(Motor *o, int r) {
    switch (r) {
    case 0x02: return o->ifcnt & 255; case 0x06: return 0x21u << 24 | (o->en ? 1 : 0) | (o->addr & 1) << 2 | (o->addr >> 1 & 1) << 3 | (diag2209(o) ? 16 : 0) | (o->step ? 128 : 0) | (o->dir ? 512 : 0);
    case 0x12: { double dt = cyc_s(o->m, o->m->c.cyc) - o->last_step; return dt > .1 ? 0xfffff : (u32)(o->period * 12e6 / drv_mres(o)); }
    case 0x41: return o->stalled ? 0 : 300; case 0x6a: return o->mscnt;
    case 0x6f: { bool stst = cyc_s(o->m, o->m->c.cyc) - o->last_step > .1; int irun = o->reg[0x10] >> 8 & 31, ih = o->reg[0x10] & 31; return (stst ? 1u << 31 : 0) | (o->reg[0] & 4 ? 0 : 1u << 30) | (u32)(stst ? ih : irun) << 16; }
    }
    return o->reg[r];
}
static void wr2209(Motor *o, int r, u32 v) {
    o->ifcnt++; o->wrote_any = true;
    if (r == 1) o->reg[1] &= ~v; else o->reg[r] = v;
    if (r == 0x10 || r == 0x6c || r == 0) motor_state(o);
}
static void reset2209(Motor *o) { memset(o->reg, 0, sizeof o->reg); o->reg[0] = 0x101; o->reg[1] = 1; o->reg[0x10] = 0x1f00 | 16; o->reg[0x11] = 20; o->reg[0x6c] = 0x10000053; o->reg[0x70] = 0xc10d0024; o->reg[7] = 0xe; o->ifcnt = 0; }
static int level_at(Uart *u, u64 t) { int l = 1; for (int i = 0; i < u->ne && u->edge[i] <= t; i++) l = !l; return l; }
static void uart_decode(Uart *u) {
    if (u->ne < 5) { u->ne = 0; return; }
    double bit = (double)(u->edge[4] - u->edge[0]) / 4; u8 b[16]; int n = 0; u64 t = u->edge[0], end = u->edge[u->ne - 1], stop = t;
    while (n < 16) {
        int i = 0; while (i < u->ne && (u->edge[i] < t || (i & 1))) i++;       // next falling edge
        if (i >= u->ne) break;
        t = u->edge[i]; int v = 0; for (int k = 0; k < 8; k++) v |= level_at(u, t + (u64)((k + 1.5) * bit)) << k;
        if (!level_at(u, t + (u64)(9.5 * bit))) break;
        b[n++] = v; stop = t + (u64)(10 * bit); t += (u64)(9.5 * bit); if (t > end) break;
    }
    u->ne = 0;
    if ((n != 4 && n != 8) || (b[0] & 15) != 5 || crc8(b, n - 1) != b[n - 1]) { u->ignored++; return; }
    for (int i = 0; i < nmot; i++) {
        Motor *o = &mot[i]; if (o->drv != D_2209 || o->sel != (int)(u - uarts) || o->addr != b[1]) continue;
        if (n == 8 && b[2] & 0x80) wr2209(o, b[2] & 127, (u32)b[3] << 24 | b[4] << 16 | b[5] << 8 | b[6]);
        else if (n == 4) {
            u32 v = rd2209(o, b[2] & 127); u8 *r = u->reply; r[0] = 5; r[1] = 255; r[2] = b[2]; r[3] = v >> 24; r[4] = v >> 16; r[5] = v >> 8; r[6] = v; r[7] = crc8(r, 7);
            int d = o->reg[3] >> 8 & 15; u->bit = bit; u->rstart = stop + (u64)((8 * (d | 1) - .5) * bit);   /* counted from the middle of the stop bit, where a receiver samples it (assumed) */ u->replying = true;
        }
    }
}
static void on_tx(void *dev, int id, int lvl, u64 cyc) {
    Uart *u = dev; (void)id; if (lvl == u->lvl) return; u->lvl = lvl;
    if (!u->ne && lvl) return;
    if (u->ne && (double)(cyc - u->edge[u->ne - 1]) > 1e-3 * u->m->hz) u->ne = 0;
    if (u->ne < N(u->edge)) u->edge[u->ne++] = cyc;
    if (u->ne < 5) { cpu_set_event(&u->m->c, EV_DEV, cyc + (u64)(u->m->hz / 1000)); return; }
    double bit = (double)(u->edge[4] - u->edge[0]) / 4; int at = (int)((double)(cyc - u->edge[0]) / bit + .5);   // bits come without gaps, so the byte in progress ends here:
    cpu_set_event(&u->m->c, EV_DEV, u->edge[0] + (u64)(((at / 10 + 1) * 10 + .3) * bit));
}
static int uart_rx(void *dev, int id, MCU *m) {
    Uart *u = dev; (void)id; int l = u->tx == u->rx ? 1 : u->lvl;
    if (u->replying) { double k = ((double)m->c.cyc - (double)u->rstart) / u->bit; if (k >= 80) u->replying = false;
        else if (k >= 0) { int by = (int)k / 10, bi = (int)k % 10; int v = bi == 0 ? 0 : bi == 9 ? 1 : u->reply[by] >> (bi - 1) & 1; l &= v; } }
    return l;
}
static int diag_in(void *dev, int id, MCU *m) { (void)id; (void)m; return diag2209(dev); }

/* TMC5160 over SPI: 40 bits, the answer belongs to the request before */
static void on_cs5160(void *dev, int id, int lvl, u64 cyc) {
    Motor *o = dev; (void)id; (void)cyc; if (lvl == o->cs) return; o->cs = lvl;
    if (!lvl) { o->sh64 = 0; o->shbits = 0; return; }
    if (o->shbits != 40) return;
    int a = o->sh64 >> 32 & 127; u32 v = (u32)o->sh64;
    if (o->sh64 >> 39 & 1) { if (a == 1) o->reg[1] &= ~v; else o->reg[a] = v; o->wrote_any = true; if (a == 0x10 || a == 0x6c || a == 0x0b) motor_state(o); o->resp = v; }
    else o->resp = a == 4 ? 0x30u << 24 | 0x40 | (o->en ? 16 : 0) | (o->step ? 1 : 0) | (o->dir ? 2 : 0) : a == 0x6a ? (u32)o->mscnt : a == 0x6f ? (cyc_s(o->m, cyc) - o->last_step > .1 ? 1u << 31 : 0) : o->reg[a];
}
/* TMC2660 over SPI */
static void on_cs(void *dev, int id, int lvl, u64 cyc) {
    Motor *o = dev; (void)id; (void)cyc; if (lvl == o->cs) return; o->cs = lvl;
    if (!lvl) { int rs = o->reg[7] >> 4 & 3; bool st = cyc_s(o->m, cyc) - o->last_step > .1; u32 f = (st ? 1 << 7 : 0) | (o->stalled ? 1 : 0);
        u32 top = rs == 0 ? (u32)o->mscnt : rs == 1 ? (u32)(o->stalled ? 0 : 300) : (u32)((o->stalled ? 0 : 300) >> 5) << 5 | (o->reg[6] & 31);
        o->shreg = 0; o->shbits = 0; o->resp = (top << 10 | f) << 4; return; }
    if (o->shbits < 20) return;
    u32 v = o->shreg & 0xfffff; int r = v >> 17; if (r < 4) r = 0;
    o->reg[r] = v & (r == 0 ? 0x3ffff : 0x1ffff); o->wrote_any = true; motor_state(o);
}
static int spi_xfer(void *dev, MCU *m, int bus, int mosi) {
    (void)dev; (void)bus; int r = 0xff;
    for (int i = 0; i < nmot; i++) { Motor *o = &mot[i]; if (o->m != m || o->cs) continue;
        if (o->drv == D_5160) { r = o->shbits == 0 ? (o->reg[1] & 1) : o->resp >> (32 - o->shbits) & 255; o->sh64 = o->sh64 << 8 | (mosi & 255); o->shbits += 8; continue; }
        if (o->drv != D_2660) continue;
        r = o->resp >> 16 & 255; o->resp <<= 8; o->shreg = o->shreg << 8 | (mosi & 255); o->shbits += 8; }
    return r;
}

/* ---------------- end switches and probes ---------------- */
typedef struct { char name[24], mode[16]; MCU *m; int pin, axis, side, pressed_lvl, open_lvl, fault; double at; int last; double dx, dy, z; bool probe, spot; double sx, sy; } Switch;   // fault: 1 inverted 2 dead
static Switch sw[16]; static int nsw;
static bool sw_pressed(Switch *s) {
    if (s->probe) { double X = ax[AX_X].pos + s->dx, Y = ax[AX_Y].pos + s->dy; if (X < bed.x0 || X > bed.x1 || Y < bed.y0 || Y > bed.y1) return false; return plane_at(X, Y) <= s->z; }
    if (s->spot && hypot(ax[AX_X].pos - s->sx, ax[AX_Y].pos - s->sy) > 4) return false;     // a pin the nozzle pushes: 4 mm radius (assumed)
    double p = s->spot ? gap() : ax[s->axis].pos; return s->side > 0 ? p >= s->at : p <= s->at;
}
static int sw_in(void *dev, int id, MCU *m) {
    Switch *s = dev; (void)id; (void)m; bool p = sw_pressed(s);
    if (s->fault == 2) p = false;
    if (s->fault == 3) p = true;
    if (s->fault == 4) return -1;                                  // wire broken: only the pull-up is left
    int l = p ? s->pressed_lvl : s->open_lvl; return s->fault == 1 && l >= 0 ? !l : s->fault == 1 ? s->pressed_lvl : l;
}
/* BLTouch: 50 Hz servo pulses in, a level out */
typedef struct { MCU *m; int ctl, lvl; u64 rise; bool down, touch, alarm; double z, dx, dy, trig_t, stroke; int up_high; bool pushed; int fault; } Touch;     // fault: as Switch, 5 = the pin is jammed and stays up
static Touch bl; static bool have_bl;
static double bl_gap(void) { return plane_at(ax[AX_X].pos + bl.dx, ax[AX_Y].pos + bl.dy); }
static void on_ctl(void *dev, int id, int lvl, u64 cyc) {
    (void)dev; if (id) lvl = !lvl; if (lvl == bl.lvl) return; bl.lvl = lvl;
    if (lvl) { bl.rise = cyc; return; }
    double us = (double)(cyc - bl.rise) / bl.m->hz * 1e6; const char *c = NULL; bool d = bl.down, to = bl.touch;
    if (us > 600 && us < 700) { bl.down = !bl.alarm; bl.touch = false; c = "pin down"; }
    else if (us > 1120 && us < 1210) { bl.touch = true; c = "touch mode"; }
    else if (us > 1430 && us < 1520) { bl.down = false; bl.touch = false; c = "pin up"; }
    else if (us > 2140 && us < 2240) { bl.alarm = false; bl.down = false; bl.touch = false; c = "reset"; }
    else if (us > 1730 && us < 1830) c = "self test";
    if (c && (d != bl.down || to != bl.touch)) { ev_open("endstop"); ev_str("name", "bltouch"); ev_str("command", c); ev_num("pin_down", bl.down); ev_close(); }
}
static int bl_level(MCU *m) {
    if (bl.fault == 5) bl.down = false;
    double t = cyc_s(m, m->c.cyc), g = bl_gap(); bool push = bl.down && g <= bl.z;
    if (push && !bl.pushed) { bl.trig_t = t; if (!bl.touch) bl.down = false; }     // outside touch mode it pulls the pin up by itself
    bl.pushed = push;
    if (bl.touch) return bl.down ? push : bl.up_high;
    return t - bl.trig_t < 0.010;                                  // 10 ms pulse
}
static int bl_in(void *dev, int id, MCU *m) { (void)dev; (void)id; int l = bl_level(m); return bl.fault == 1 ? !l : bl.fault == 2 ? 0 : bl.fault == 3 ? 1 : bl.fault == 4 ? -1 : l; }

/* ---------------- heaters, fans, sensors ---------------- */
typedef struct { char name[24]; MCU *m; int active; double watts, cap, loss, lag, amb, T, Ts, on, duty, t, onacc, tmax, wear; double pull, r25, sh[3]; double fanloss; int fan; int fault, bed; double flt_at, fval; double evT, evt; bool evon; double accel; int lvl; double limit; bool burnt; int follow; } Heater;
typedef struct { char name[24]; MCU *m; int active; double on, t, acc, evd, win; int lvl; double ev_t; double duty; } Fan;
static Heater ht[8]; static int nht; static Fan fan[8]; static int nfan;
static void fan_adv(Fan *f, double t) { if (t > f->t) { f->acc += f->on * (t - f->t); f->t = t; } }
static void heat_adv(Heater *h, double t) {
    while (h->t < t) {
        double dt = t - h->t; if (dt > .02) dt = .02;
        double loss = h->loss + (h->fan >= 0 ? h->fanloss * fan[h->fan].duty : 0);
        h->T += dt * (h->watts * h->on - loss * (h->T - h->amb)) / h->cap;
        h->Ts += (h->T - h->Ts) * (1 - exp(-dt / h->lag));
        h->onacc += h->on * dt; h->t += dt; if (h->T > h->tmax) h->tmax = h->T;
        if (h->limit > 0 && h->T > h->limit && !h->burnt) { h->burnt = true; char b[160]; snprintf(b, sizeof b, "%s is at %.0f C, above the %.0f C its parts stand", h->name, h->T, h->limit); ev_fault_now("overheat", b); }
    }
}
static void on_heat(void *dev, int id, int lvl, u64 cyc) { Heater *h = dev; (void)id; heat_adv(h, cyc_s(h->m, cyc)); h->on = lvl == h->active; }
static void on_heat_pwm(void *dev, int id, double d, u64 cyc) { Heater *h = dev; (void)id; heat_adv(h, cyc_s(h->m, cyc)); h->on = d < 0 ? 0 : h->active ? d : 1 - d; }
static void on_fan(void *dev, int id, int lvl, u64 cyc) { Fan *f = dev; (void)id; fan_adv(f, cyc_s(f->m, cyc)); f->on = lvl == f->active; }
static void on_fan_pwm(void *dev, int id, double d, u64 cyc) { Fan *f = dev; (void)id; fan_adv(f, cyc_s(f->m, cyc)); f->on = d < 0 ? 0 : f->active ? d : 1 - d; }
static double therm_r(Heater *h, double T) {        // Steinhart-Hart solved for R
    double k = 1 / (T + 273.15), a = h->sh[0], b = h->sh[1], c = h->sh[2], L = log(h->r25);
    if (c == 0) return exp((k - a) / b);
    for (int i = 0; i < 30; i++) { double f = a + b * L + c * L * L * L - k, g = b + 3 * c * L * L; L -= f / g; if (fabs(f / g) < 1e-12) break; } return exp(L);
}
static double heat_adc(void *dev, int id) {
    Heater *h = dev; (void)id; heat_adv(h, cyc_s(h->m, h->m->c.cyc));
    double T = h->Ts; if (h->follow >= 0) { heat_adv(&ht[h->follow], cyc_s(h->m, h->m->c.cyc)); T = ht[h->follow].Ts; }     // a second sensor in the same place
    switch (h->fault) { case 1: T = h->amb; break; case 2: return 1; case 3: return 0; case 4: T = h->fval; break; }
    double r = therm_r(h, T); return r / (r + h->pull);
}

/* WS2812 / SK6812 lights */
typedef struct { char name[24]; MCU *m; int n, bpp; u64 rise, fall; int lvl, bits; u8 d[64 * 4], shown[64 * 4]; bool dirty; int bad; } Led;
static Led led[6]; static int nled;
static void on_led(void *dev, int id, int lvl, u64 cyc) {
    Led *l = dev; (void)id; if (lvl == l->lvl) return; l->lvl = lvl;
    if (lvl) { if ((double)(cyc - l->fall) > 50e-6 * l->m->hz) l->bits = 0; l->rise = cyc; return; }
    double ns = (double)(cyc - l->rise) / l->m->hz * 1e9; l->fall = cyc; int k = l->bits++;
    if (ns > 1500) l->bad++;
    if (k / 8 < l->n * l->bpp) { u8 *b = &l->d[k / 8]; int s = 7 - k % 8; *b = (*b & ~(1 << s)) | (ns > 480) << s; l->dirty = true; }
}

/* SX1509 port expander on the DueX */
static struct { bool on; MCU *m; int bus, addr, reg, n; u8 r[128]; bool sel; double duty[16]; } sx;
static int i2c_op(void *dev, MCU *m, int bus, int op, int v) {
    (void)dev; if (op == 0) { sx.sel = sx.on && m == sx.m && bus == sx.bus && (v >> 1) == sx.addr; sx.n = 0; return sx.sel; }
    if (!sx.sel) return 0;
    if (op == 1) { if (!sx.n++) sx.reg = v & 127; else { if (sx.reg == 0x7d && v == 0x34) { memset(sx.r, 0, 128); sx.r[0xe] = sx.r[0xf] = 0xff; } sx.r[sx.reg] = v; sx.reg = (sx.reg + 1) & 127; } return 1; }
    if (op == 2) { int x = sx.r[sx.reg]; sx.reg = (sx.reg + 1) & 127; return x; }
    if (op == 3) {
        static const u8 ion[16] = { 0x2a, 0x2d, 0x30, 0x33, 0x36, 0x3b, 0x40, 0x45, 0x4a, 0x4d, 0x50, 0x53, 0x56, 0x5b, 0x5f, 0x65 };
        for (int p = 0; p < 16; p++) { int hi = p < 8; bool in = sx.r[hi ? 0xf : 0xe] >> (p & 7) & 1, d = sx.r[hi ? 0x11 : 0x10] >> (p & 7) & 1, dr = sx.r[hi ? 0x21 : 0x20] >> (p & 7) & 1;
            double q = in ? 0 : dr ? (d ? 0 : sx.r[ion[p]] / 255.0) : d; if (fabs(q - sx.duty[p]) > .002) { sx.duty[p] = q; ev_open("fan"); char b[16]; snprintf(b, sizeof b, "duex_pin%d", p); ev_str("name", b); ev_num("duty", q); ev_close(); } }
    }
    return 1;
}

/* ---------------- building the machine ---------------- */
const char *kv(Line *l, const char *k, const char *def) { for (int i = 0; i < l->n; i++) if (!strcmp(l->kv[i].k, k)) return l->kv[i].v; if (!def) { fprintf(stderr, "machine: '%s' needs %s=\n", l->type, k); exit(3); } return def; }
double kvf(Line *l, const char *k, double def) { const char *v = kv(l, k, "\1"); return *v == 1 ? def : atof(v); }
static MCU *kmcu(Line *l) { const char *n = kv(l, "mcu", "main"); for (int i = 0; i < nmcu; i++) if (!strcmp(mcus[i]->name, n)) return mcus[i]; fprintf(stderr, "machine: no board '%s'\n", n); exit(3); }
static int kpin(Line *l, MCU *m, const char *k) { const char *s = kv(l, k, ""); if (!*s) return -1; int p = pin_parse(m, s); if (p < 0) { fprintf(stderr, "machine: %s has no pin '%s'\n", m->name, s); exit(3); } return p; }
static void cpy(char *d, const char *s) { snprintf(d, 24, "%s", s); }
static int axis_id(const char *s) { for (int i = 0; i < NAX; i++) if (!strcmp(axn[i], s)) return i; fprintf(stderr, "machine: axis '%s'?\n", s); exit(3); }
void dev_add(Line *l) {
    const char *t = l->type;
    if (!strcmp(t, "kinematics")) corexy = !strcmp(kv(l, "type", NULL), "corexy");
    else if (!strcmp(t, "axis")) { Axis *a = &ax[axis_id(kv(l, "name", NULL))]; a->used = true; a->lo = kvf(l, "lo", -1e9); a->hi = kvf(l, "hi", 1e9); a->pos = a->last_pos = a->at_event = a->v_pos = kvf(l, "start", 0); }
    else if (!strcmp(t, "bed")) { bed.on = true; bed.x0 = kvf(l, "x0", 0); bed.x1 = kvf(l, "x1", 0); bed.y0 = kvf(l, "y0", 0); bed.y1 = kvf(l, "y1", 0); }
    else if (!strcmp(t, "motor")) {
        Motor *o = &mot[nmot++]; MCU *m = o->m = kmcu(l); const char *r = kv(l, "axis", NULL); cpy(o->name, kv(l, "name", NULL));
        o->role = !strcmp(r, "x") ? 0 : !strcmp(r, "y") ? 1 : !strcmp(r, "a") ? 2 : !strcmp(r, "b") ? 3 : !strcmp(r, "e") ? 4 : 5;
        if (o->role == 5) { o->role = 5 + npiv; piv[npiv].x = kvf(l, "at_x", 0); piv[npiv].y = kvf(l, "at_y", 0); piv[npiv].dz = kvf(l, "tilt", 0); npiv++; }
        o->plus = (int)kvf(l, "plus", 1); o->mm256 = kvf(l, "mm_per_turn", 0) / (kvf(l, "full_steps", 200) * 256); o->imax = kvf(l, "rated_amps", 0);
        o->rsense = kvf(l, "rsense", .11); o->mode_ms = 256 / (int)kvf(l, "microsteps", 16); o->en = 1; o->last_step = -10;
        const char *d = kv(l, "driver", "none"); o->diag = -1; o->cs = 1;
        if (!strcmp(d, "tmc2209")) {
            o->drv = D_2209; o->addr = (int)kvf(l, "addr", 0); reset2209(o); int tx = kpin(l, m, "uart_tx"), rx = kpin(l, m, "uart_rx"), i;
            for (i = 0; i < nuart; i++) if (uarts[i].m == m && uarts[i].tx == tx && uarts[i].rx == rx) break;
            if (i == nuart) { Uart *u = &uarts[nuart++]; u->m = m; u->tx = tx; u->rx = rx; u->lvl = 1; pin_hook(m, tx, 1, on_tx, u, 0); m->pin[rx].in = uart_rx; m->pin[rx].in_dev = u; }
            o->sel = i;
            int g = kpin(l, m, "diag"); if (g >= 0) { m->pin[g].in = diag_in; m->pin[g].in_dev = o; }
        } else if (!strcmp(d, "tmc5160")) { o->drv = D_5160; o->reg[1] = 1; o->reg[0x6c] = 0x10410150; pin_hook(m, kpin(l, m, "cs"), 1, on_cs5160, o, 0); buses.spi = spi_xfer; }
        else if (!strcmp(d, "tmc2660")) { o->drv = D_2660; pin_hook(m, kpin(l, m, "cs"), 1, on_cs, o, 0); buses.spi = spi_xfer; }
        pin_hook(m, kpin(l, m, "dir"), 0, on_dir, o, 0); pin_hook(m, kpin(l, m, "en"), 1, on_en, o, 0); pin_hook(m, kpin(l, m, "step"), 0, on_step, o, 0);
    } else if (!strcmp(t, "switch") || !strcmp(t, "probe")) {
        Switch *s = &sw[nsw++]; s->m = kmcu(l); cpy(s->name, kv(l, "name", "probe")); s->pin = kpin(l, s->m, "pin"); s->probe = *t == 'p'; s->last = -1;
        s->pressed_lvl = (int)kvf(l, "pressed", 0); s->open_lvl = (int)kvf(l, "open", -1);
        if (s->probe) { s->dx = kvf(l, "dx", 0); s->dy = kvf(l, "dy", 0); s->z = kvf(l, "z", 1); s->axis = AX_Z; }
        else { s->axis = axis_id(kv(l, "axis", NULL)); s->side = !strcmp(kv(l, "side", "min"), "max") ? 1 : -1; s->at = kvf(l, "at", 0); s->spot = *kv(l, "spot_x", ""); if (s->spot) { s->sx = kvf(l, "spot_x", 0); s->sy = kvf(l, "spot_y", 0); } }
        s->m->pin[s->pin].in = sw_in; s->m->pin[s->pin].in_dev = s;
    } else if (!strcmp(t, "bltouch")) {
        have_bl = true; bl.m = kmcu(l); bl.dx = kvf(l, "dx", 0); bl.dy = kvf(l, "dy", 0); bl.z = kvf(l, "z", 1); bl.up_high = (int)kvf(l, "touch_up_level", 1); bl.trig_t = -1;
        // the control pin of the Duet's heater outputs passes a transistor: low at the chip = high at the probe
        int p = kpin(l, bl.m, "control"); bl.lvl = 0; { int inv = (int)kvf(l, "control_inverted", 0); pin_hook(bl.m, p, inv, on_ctl, &bl, inv); }
        p = kpin(l, bl.m, "sensor"); bl.m->pin[p].in = bl_in; bl.m->pin[p].in_dev = &bl;
    } else if (!strcmp(t, "fan")) {
        Fan *f = &fan[nfan++]; f->m = kmcu(l); cpy(f->name, kv(l, "name", NULL)); f->active = (int)kvf(l, "active", 1); int p = kpin(l, f->m, "pin");
        f->m->pin[p].pwm = on_fan_pwm; f->m->pin[p].pwm_dev = f; pin_hook(f->m, p, !f->active, on_fan, f, 0);
    } else if (!strcmp(t, "heater") || !strcmp(t, "thermistor")) {
        Heater *h = &ht[nht++]; h->m = kmcu(l); cpy(h->name, kv(l, "name", NULL)); h->active = (int)kvf(l, "active", 1); h->watts = kvf(l, "watts", 0); h->cap = kvf(l, "capacity", 10); h->loss = kvf(l, "loss", .1); h->lag = kvf(l, "lag", 1);
        h->amb = h->T = h->Ts = h->tmax = kvf(l, "ambient", 22); h->T = h->Ts = h->tmax = kvf(l, "start", h->amb); h->pull = kvf(l, "pullup", 4700); h->limit = kvf(l, "limit", 0); h->fan = -1; h->fanloss = kvf(l, "fan_loss", 0); h->evT = -99;
        h->follow = -1; const char *fo = kv(l, "follows", ""); for (int i = 0; i < nht - 1; i++) if (*fo && !strcmp(ht[i].name, fo)) h->follow = i;
        const char *fn = kv(l, "cooled_by", ""); for (int i = 0; i < nfan; i++) if (*fn && !strcmp(fan[i].name, fn)) h->fan = i;
        sscanf(kv(l, "sh", NULL), "%lf,%lf,%lf", &h->sh[0], &h->sh[1], &h->sh[2]); h->r25 = 1e5;
        int p = kpin(l, h->m, "pin"); if (p >= 0) { h->m->pin[p].pwm = on_heat_pwm; h->m->pin[p].pwm_dev = h; pin_hook(h->m, p, !h->active, on_heat, h, 0); }
        MCU *sm = h->m; p = kpin(l, sm, "sensor"); sm->pin[p].adc = heat_adc; sm->pin[p].adc_dev = h;
    } else if (!strcmp(t, "led")) {
        Led *e = &led[nled++]; e->m = kmcu(l); cpy(e->name, kv(l, "name", NULL)); e->n = (int)kvf(l, "count", 1); e->bpp = (int)kvf(l, "bytes", 3); pin_hook(e->m, kpin(l, e->m, "pin"), 0, on_led, e, 0);
    } else if (!strcmp(t, "sx1509")) { sx.on = true; sx.m = kmcu(l); sx.bus = (int)kvf(l, "bus", 0); sx.addr = (int)kvf(l, "addr", 62); buses.i2c = i2c_op; }
    else { fprintf(stderr, "machine: what is '%s'?\n", t); exit(3); }
}
void dev_finish(void) { for (int i = 0; i < npiv; i++) piv[i].z = ax[AX_Z].pos + piv[i].dz; }
void dev_mcu_reset(MCU *m) { for (int i = 0; i < nuart; i++) if (uarts[i].m == m) { uarts[i].ne = 0; uarts[i].replying = false; } }
void dev_uart_event(MCU *m) { for (int i = 0; i < nuart; i++) if (uarts[i].m == m && uarts[i].ne) uart_decode(&uarts[i]); }

/* ---------------- regular look at everything, and events ---------------- */
void dev_tick(u64 ns) {
    static double ev_every; if (!ev_every) { const char *e = getenv("SIM_EVERY"); ev_every = e ? atof(e) : .1; if (!(ev_every >= .005 && ev_every <= 1)) ev_every = .1; }   /* seconds between two positions of a moving axis */
    double t = ns / 1e9;
    for (int i = 0; i < NAX; i++) { Axis *a = &ax[i]; if (!a->used) continue;
        double dt = t - a->v_t; if (dt >= .02) { double v = fabs(a->pos - a->v_pos) / dt; if (v > a->vmax) a->vmax = v; a->v_t = t; a->v_pos = a->pos; }
        bool stop = a->moving && t - a->moved_at > .05;
        if ((a->moving && t - a->last_pos >= ev_every && fabs(a->pos - a->at_event) > 1e-4) || stop) {
            if (stop) a->moving = false;
            if (fabs(a->pos - a->at_event) > 1e-6 || stop) { ev_open("axis"); ev_str("axis", axn[i]); ev_num("pos", a->pos); if (stop) ev_num("still", 1); ev_close(); }
            a->last_pos = t; a->at_event = a->pos;
        } }
    for (int i = 0; i < nsw; i++) { Switch *s = &sw[i]; int p = sw_pressed(s); if (p != s->last) { if (s->last >= 0 || p) { ev_open("endstop"); ev_str("name", s->name); ev_num("pressed", p); ev_num("level", pin_read(s->m, s->pin)); ev_num("axis_pos", ax[s->axis].pos); ev_close(); } s->last = p; } }
    for (int i = 0; i < nfan; i++) { Fan *f = &fan[i]; fan_adv(f, t); if (t - f->win < .1) continue; f->duty = f->acc / (t - f->win); f->acc = 0; f->win = t; if (f->duty > 1) f->duty = 1;
        if (fabs(f->duty - f->evd) > .03) { f->evd = f->duty; ev_open("fan"); ev_str("name", f->name); ev_num("duty", f->duty); ev_close(); } }
    for (int i = 0; i < nht; i++) { Heater *h = &ht[i]; if (h->follow >= 0) continue; heat_adv(h, t); if (t - h->evt < 1) continue; h->duty = h->onacc / (t - h->evt); h->onacc = 0; h->evt = t; bool on = h->duty > .001;
        if (fabs(h->T - h->evT) >= .5 || on != h->evon) { h->evT = h->T; h->evon = on; ev_open("heater"); ev_str("heater", h->name); ev_num("temp", h->T); if (h->watts) ev_num("duty", h->duty); ev_close(); } }
    for (int i = 0; i < nled; i++) { Led *l = &led[i]; if (l->dirty && !l->lvl && (double)(l->m->c.cyc - l->fall) > 80e-6 * l->m->hz) { l->dirty = false; int n = l->n * l->bpp;
        if (memcmp(l->d, l->shown, n)) { memcpy(l->shown, l->d, n); char b[260] = ""; for (int k = 0; k < n && k < 60; k++) sprintf(b + 2 * k, "%02x", l->d[k]); ev_open("screen"); ev_str("light", l->name); ev_str("bytes", b); ev_close(); } } }
}
static Heater *hfind(const char *n) { for (int i = 0; i < nht; i++) if (!strcmp(ht[i].name, n)) return &ht[i]; return NULL; }
bool dev_command(char *line, char *reply, int n) {
    char a[32] = "", b[32] = "", c[32] = ""; double v = 0; sscanf(line, "%31s %31s %31s %lf", a, b, c, &v);
    if (!strcmp(a, "sensor")) { Heater *h = hfind(b); if (!h) { snprintf(reply, n, "error no heater %s", b); return true; }
        h->fault = !strcmp(c, "out") ? 1 : !strcmp(c, "open") ? 2 : !strcmp(c, "short") ? 3 : !strcmp(c, "fixed") ? 4 : 0; h->fval = v; snprintf(reply, n, "ok"); return true; }
    if (!strcmp(a, "heater")) { Heater *h = hfind(b); if (!h) { snprintf(reply, n, "error"); return true; } if (!strcmp(c, "watts")) h->watts = v; snprintf(reply, n, "ok"); return true; }
    if (!strcmp(a, "switch")) {
        static const char *how[] = { "ok", "inverted", "dead", "stuck", "broken", "jammed" }; bool touch = have_bl && !strcmp(b, "bltouch"); int k = 0; while (k < 6 && strcmp(c, how[k])) k++;
        if (k == 6 || (k == 5 && !touch)) { snprintf(reply, n, "error a switch can be ok, inverted, dead, stuck or broken, a bltouch also jammed; not '%s'", c); return true; }
        if (touch) { bl.fault = k; snprintf(reply, n, "ok"); return true; }
        for (int i = 0; i < nsw; i++) if (!strcmp(sw[i].name, b)) { sw[i].fault = k; snprintf(reply, n, "ok"); return true; }
        snprintf(reply, n, "error no switch %s", b); return true; }
    if (!strcmp(a, "driver")) { for (int i = 0; i < nmot; i++) if (!strcmp(mot[i].name, b)) { mot[i].addr = !strcmp(c, "dead") ? 99 : mot[i].addr; snprintf(reply, n, "ok"); return true; } }
    return false;
}
void dev_state(FILE *f) {
    fprintf(f, "\"axes\":{"); int k = 0;
    for (int i = 0; i < NAX; i++) if (ax[i].used) fprintf(f, "%s\"%s\":{\"pos\":%.4f,\"travel\":%.2f,\"lost_mm\":%.3f,\"max_speed\":%.1f}", k++ ? "," : "", axn[i], ax[i].pos, ax[i].travel, ax[i].over, ax[i].vmax);
    fprintf(f, "},\"heaters\":{"); for (int i = 0; i < nht; i++) if (ht[i].follow < 0) fprintf(f, "%s\"%s\":{\"temp\":%.2f,\"max\":%.2f,\"on\":%.3f,\"watts\":%.0f}", i ? "," : "", ht[i].name, ht[i].T, ht[i].tmax, ht[i].on, ht[i].watts);
    fprintf(f, "},\"fans\":{"); for (int i = 0; i < nfan; i++) fprintf(f, "%s\"%s\":%.2f", i ? "," : "", fan[i].name, fan[i].on);
    fprintf(f, "},\"motors\":{"); for (int i = 0; i < nmot; i++) fprintf(f, "%s\"%s\":{\"on\":%s,\"amps_rms\":%.3f,\"steps_while_off\":%lld}", i ? "," : "", mot[i].name, mot[i].energised ? "true" : "false", mot[i].irms, (long long)mot[i].lost_off);
    fprintf(f, "},\"switches\":{"); for (int i = 0; i < nsw; i++) fprintf(f, "%s\"%s\":%d", i ? "," : "", sw[i].name, sw_pressed(&sw[i]));
    fprintf(f, "},\"z_screws\":["); for (int i = 0; i < npiv; i++) fprintf(f, "%s%.4f", i ? "," : "", piv[i].z);
    fprintf(f, "],\"nozzle_gap\":%.4f,\"deepest_nozzle\":%.3f", gap(), bed.worst);
}
