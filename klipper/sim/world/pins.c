// Pins: who drives them, what level they have, and who is told when that changes.
#include <stdlib.h>
#include <string.h>
#include "board.h"
Buses buses;
void *xcalloc(size_t n) { void *p = calloc(1, n); if (!p) abort(); return p; }
int load_file(const char *path, u8 *dst, u32 max) {
    FILE *f = fopen(path, "rb"); if (!f) return -1;
    int n = fread(dst, 1, max, f); fclose(f); return n;
}
int pin_parse(MCU *m, const char *s) {
    int n = -1;
    if (m->port_bits) {
        if (s[0] != 'P' || s[1] < 'A' || s[1] > 'I') return -1;
        n = (s[1] - 'A') * m->port_bits + atoi(s + 2);
    } else if (!strncmp(s, "gpio", 4)) n = atoi(s + 4);
    return n < m->npin ? n : -1;
}
const char *pin_name(MCU *m, int p) {
    static char b[4][24]; static int i; char *r = b[i++ & 3];
    if (m->port_bits) snprintf(r, 24, "P%c%d", 'A' + p / m->port_bits, p % m->port_bits); else snprintf(r, 24, "gpio%d", p);
    return r;
}
void pin_hook(MCU *m, int p, int idle, void (*fn)(void *, int, int, u64), void *dev, int id) {
    Hook *h = xcalloc(sizeof *h); h->fn = fn; h->dev = dev; h->id = id; h->idle = idle; h->next = m->pin[p].hooks; m->pin[p].hooks = h;
    fn(dev, id, idle, m->c.cyc);
}
// level as seen by a listener: 0/1 driven, 2 = nobody drives it (the listener's own idle level counts)
static int level_of(Pin *q) { return q->mode == 0 && q->oe ? q->out : q->pull > 0 ? 1 : q->pull < 0 ? 0 : 2; }
void pin_update(MCU *m, int p) {
    Pin *q = &m->pin[p]; int l = q->mode == 2 && q->pwm ? 3 : level_of(q);
    if (l == q->last) return;
    if (q->last == 3 && q->pwm) q->pwm(q->pwm_dev, q->pwm_id, -1, m->c.cyc);
    q->last = l;
    if (l == 3) { q->pwm(q->pwm_dev, q->pwm_id, q->duty, m->c.cyc); return; }
    for (Hook *h = q->hooks; h; h = h->next) h->fn(h->dev, h->id, l == 2 ? h->idle : l, m->c.cyc);
}
void pin_duty(MCU *m, int p, double duty) {
    Pin *q = &m->pin[p]; if (q->duty == duty && q->last == 3) return;
    q->duty = duty; if (q->mode == 2 && q->pwm) { q->last = 3; q->pwm(q->pwm_dev, q->pwm_id, duty, m->c.cyc); }
}
int pin_read(MCU *m, int p) {
    Pin *q = &m->pin[p]; if (q->mode == 1) return 0;
    if (q->mode == 0 && q->oe) return q->out;
    int v = q->in ? q->in(q->in_dev, q->in_id, m) : -1;
    if (v >= 0) return v;
    return q->pull > 0;
}
double pin_adc(MCU *m, int p) { Pin *q = &m->pin[p]; return q->adc ? q->adc(q->adc_dev, q->adc_id) : 0; }
int adc_code(MCU *m, double v, int max) {   // +-1 count of noise, always the same sequence
    m->rng = m->rng * 1664525u + 1013904223u;
    int n = (int)(v * max + 0.5) + (int)(m->rng >> 30) % 3 - 1;
    return n < 0 ? 0 : n > max ? max : n;
}
