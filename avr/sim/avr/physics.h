/* physics.h - the world outside the processor: things that get hot, switches, axes that hit the frame.
 *
 * All numbers that belong to one machine (watts, grams, places) are in machines/NAME.toml; the shared
 * default sets, with where each number comes from, are in sim/physics.toml. Here are only the laws.
 *
 * HEATER. One lump of metal with a sensor in it:
 *     C  * dT/dt  = P * duty - (H + Hfan * fan) * (T - ambient)       C in J/K, P in W, H in W/K
 *          dTs/dt = R * (T - Ts)                                     R in 1/s: how fast the sensor follows
 *   This is the same model, with the same four numbers, as Marlin's own model-based temperature control
 *   (MPC_BLOCK_HEAT_CAPACITY, MPC_HEATER_POWER, MPC_AMBIENT_XFER_COEFF, MPC_SENSOR_RESPONSIVENESS).
 *   Left out: radiation, heat into the plastic, the hot end warming the bed.
 *   The sensor can fall out (reads room temperature, the block goes on heating), break (open) or short.
 *
 * SWITCH. Closed when the axis is at or past a place. No bounce, no hysteresis.
 *   A bed probe is a switch on Z that sees the bed only while the nozzle plus its offset is over it.
 *
 * AXIS. Steps move it. At the end of its travel it stops: further steps are lost (as a real motor skips),
 *   the first one is reported as fault "hit-frame". A motor that is off holds its place and ignores steps.
 */
#ifndef PHYSICS_H
#define PHYSICS_H
#define DT 0.01 /* s, thermal step; the fastest time constant used is about 1 s */

enum { S_OK, S_OUT, S_OPEN, S_SHORT };
typedef struct {
  char name[24]; double P, C, H, Hfan, R, amb;     /* see above */
  double T, Ts;                                     /* real temperature, temperature of the sensor */
  double maxT, maxTs, joule; int mode;              /* mode: S_* */
  double tab[640]; int ntab, tab0;                  /* sensor output in mV per degree C, from tab0 up */
  int mv_open, mv_short;
} heater_t;

static double sensor_mv(heater_t *h) {
  double t = h->mode == S_OUT ? h->amb : h->Ts;
  if (h->mode == S_OPEN) return h->mv_open;
  if (h->mode == S_SHORT) return h->mv_short;
  double x = t - h->tab0; if (x < 0) x = 0; if (x > h->ntab - 1.001) x = h->ntab - 1.001;
  int i = (int)x; return h->tab[i] + (h->tab[i + 1] - h->tab[i]) * (x - i);
}
static void heater_step(heater_t *h, double duty, double fan, double dt) {
  h->T += dt * (h->P * duty - (h->H + h->Hfan * fan) * (h->T - h->amb)) / h->C;
  h->Ts += dt * h->R * (h->T - h->Ts); h->joule += h->P * duty * dt;
  if (h->T > h->maxT) h->maxT = h->T; if (h->Ts > h->maxTs) h->maxTs = h->Ts;
}

typedef struct {
  char name[8]; double spm, lo, hi;                 /* true motor steps per mm; travel in mm, frame to frame */
  int limited; long pos, plo, phi, mark, seen, lost, nsteps, offsteps; double rmin, rmax; int hit;
} axis_t;
static double axis_mm(axis_t *a) { return a->pos / a->spm; }
/* one motor step; returns 1 when this step newly runs into the frame */
static int axis_step(axis_t *a, int dir) {
  a->nsteps++;
  if (a->limited && ((dir > 0 && a->pos >= a->phi) || (dir < 0 && a->pos <= a->plo))) { a->lost++; if (a->hit) return 0; a->hit = dir; return 1; }
  if (a->hit && dir != a->hit) a->hit = 0;
  a->pos += dir; return 0;
}

enum { W_NORMAL, W_INVERTED, W_DEAD, W_STUCK };
typedef struct {
  char name[16]; int axis, side; double at;         /* closed at pos <= at (side -1) or pos >= at (side 1) */
  int probe; double ox, oy, bx, by;                 /* probe: nozzle offset and bed size */
  int mode, closed, level_closed;
} switch_t;
static int switch_closed(switch_t *s, axis_t *ax) {
  double p = axis_mm(&ax[s->axis]); int c = s->side < 0 ? p <= s->at : p >= s->at;
  if (s->probe) { double x = axis_mm(&ax[0]) + s->ox, y = axis_mm(&ax[1]) + s->oy; if (x < 0 || y < 0 || x > s->bx || y > s->by) c = 0; }
  return s->mode == W_INVERTED ? !c : s->mode == W_DEAD ? 0 : s->mode == W_STUCK ? 1 : c;
}
#endif
