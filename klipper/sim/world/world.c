// The simulated world: steps the boards and the machine, and moves the shared clock (vt.h).
//   world MACHINE.conf SHM CONTROL.sock EVENTS.jsonl [speed]
// speed 0 (default) = as fast as it goes; 1 = real time, for watching it live.
#define _GNU_SOURCE
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <unistd.h>
#include <fcntl.h>
#include <poll.h>
#include <errno.h>
#include <signal.h>
#include <time.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/syscall.h>
#include <linux/futex.h>
#include "world.h"
#include "vt.h"
MCU *mcus[MAXM]; int nmcu; FILE *evf; u64 world_ns; static vt_shm *V; static int ctl = -1, lsock; static bool quit_;
void dev_uart_event(MCU *m);

/* events: one JSON object a line */
static char eb[2048]; static int en;
static double evtime(void) { u64 n = world_ns; for (int i = 0; i < nmcu; i++) { u64 x = mcu_ns(mcus[i]); if (x > n) n = x; } return n / 1e9; }
double wsec(void) { return evtime(); }
static double last_ev;
void ev_open(const char *k) { double t = evtime(); if (t < last_ev) t = last_ev; last_ev = t; en = snprintf(eb, sizeof eb, "{\"t\":%.6f,\"kind\":\"%s\"", t, k); }
void ev_num(const char *k, double v) { en += snprintf(eb + en, sizeof eb - en, ",\"%s\":%.6g", k, v); }
void ev_str(const char *k, const char *v) { en += snprintf(eb + en, sizeof eb - en, ",\"%s\":\"", k); for (; *v && en < (int)sizeof eb - 8; v++) { if (*v == '"' || *v == '\\') eb[en++] = '\\'; eb[en++] = (unsigned char)*v < 32 ? ' ' : *v; } eb[en++] = '"'; eb[en] = 0; }
void ev_close(void) { fprintf(evf, "%s}\n", eb); }
void ev_fault_now(const char *what, const char *msg) { ev_open("fault"); ev_str("what", what); ev_str("text", msg); ev_close(); }
void ev_fault(MCU *m, const char *what, const char *fmt, ...) {
    char b[256]; va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
    ev_open("fault"); ev_str("what", what); ev_str("board", m->name); ev_str("text", b); ev_close();
}

static void load(const char *path) {
    FILE *f = fopen(path, "r"); char b[4096]; if (!f) { perror(path); exit(3); }
    static Line ln[128]; int n = 0;
    while (fgets(b, sizeof b, f)) {
        char *s = strtok(b, "\t\n"); if (!s || *s == '#') continue;
        Line *l = &ln[n++]; memset(l, 0, sizeof *l); snprintf(l->type, 24, "%s", s);
        while ((s = strtok(NULL, "\t\n"))) { char *e = strchr(s, '='); if (!e) continue; *e = 0; snprintf(l->kv[l->n].k, 24, "%s", s); snprintf(l->kv[l->n++].v, 200, "%s", e + 1); }
    }
    fclose(f);
    for (int i = 0; i < n; i++) if (!strcmp(ln[i].type, "mcu")) {
        Line *l = &ln[i]; MCU *m = mcus[nmcu] = xcalloc(sizeof *m); m->idx = nmcu++; m->pty = -1; m->rng = 12345 + m->idx; m->temp = kvf(l, "temp", 35);
        snprintf(m->name, 24, "%s", kv(l, "name", NULL)); snprintf(m->fw, 512, "%s", kv(l, "firmware", NULL)); snprintf(m->link, 512, "%s", kv(l, "link", NULL)); snprintf(m->type, 16, "%s", kv(l, "board", ""));
        for (int p = 0; p < NPIN; p++) { m->pin[p].last = 2; }
        const char *c = kv(l, "chip", NULL);
        if (!strcmp(c, "stm32f103")) stm32f1_init(m); else if (!strcmp(c, "rp2040")) rp2040_init(m); else if (!strcmp(c, "sam4e8e")) sam4e_init(m); else if (!strcmp(c, "stm32f446")) stm32f4_init(m);
        else { fprintf(stderr, "machine: no model of chip '%s'\n", c); exit(3); }
        m->hz *= 1 + kvf(l, "ppm", 0) / 1e6;    // a real crystal is a little off
        for (int e = 0; e < EV_N; e++) m->c.ev[e] = NEVER;
        m->c.next_ev = NEVER;
    }
    for (int i = 0; i < n; i++) if (strcmp(ln[i].type, "mcu")) dev_add(&ln[i]);
    dev_finish();
}

static void bell_wait(u32 v, long ns) { struct timespec t = { 0, ns }; syscall(SYS_futex, &V->bell, FUTEX_WAIT, v, &t, NULL, 0); }
static void tell(void) { atomic_fetch_add(&V->epoch, 1); atomic_fetch_add(&V->gate, 1); syscall(SYS_futex, &V->gate, FUTEX_WAKE, INT32_MAX, NULL, NULL, 0); }
// All host threads waiting, and each looked at its files after the last thing anybody did?
static bool quiet(u64 *dl, int *n) {
    u32 e = V->epoch, a = V->act; *dl = NEVER; *n = 0;
    for (int i = 0; i < VT_SLOTS; i++) { vt_slot *s = &V->slot[i]; u32 st = s->state;
        if (st == VT_FREE) continue;
        if (st == VT_RUN) return false;
        if (st == VT_IDLE) { if (s->seen_epoch != e || s->seen_act != a) return false; u64 d = s->deadline; if (d < *dl) *dl = d; }
        ++*n; }
    return V->act == a;
}
static void reap(void) { for (int i = 0; i < VT_SLOTS; i++) { vt_slot *s = &V->slot[i]; if (s->state != VT_FREE && s->pid && kill(s->pid, 0) && errno == ESRCH) { s->state = VT_FREE; atomic_fetch_add(&V->act, 1); tell(); } } }

static void reply(const char *s) { if (ctl >= 0) { if (write(ctl, s, strlen(s)) < 0 || write(ctl, "\n", 1) < 0) return; } }
static bool control(void) {
    static char buf[65536]; static int bn; bool any = false;
    if (ctl < 0) { ctl = accept4(lsock, NULL, NULL, SOCK_NONBLOCK | SOCK_CLOEXEC); if (ctl < 0) return false; any = true; }
    int r = read(ctl, buf + bn, sizeof buf - 1 - bn); if (r == 0) { quit_ = true; return false; } if (r < 0) return any;
    bn += r; buf[bn] = 0; char *p = buf, *e;
    while ((e = strchr(p, '\n'))) {
        *e = 0; char rep[8192] = "ok";
        if (!strncmp(p, "event ", 6)) { double t = evtime(); if (t < last_ev) t = last_ev; last_ev = t; fprintf(evf, "{\"t\":%.6f,%s\n", t, p + 7); p = e + 1; any = true; continue; }
        if (!strcmp(p, "quit")) { quit_ = true; return true; }      // answered at the very end
        if (!strcmp(p, "state")) { FILE *f = fmemopen(rep, sizeof rep, "w"); fprintf(f, "{\"t\":%.6f,", evtime()); dev_state(f); fprintf(f, "}"); fclose(f); }
        else if (!dev_command(p, rep, sizeof rep)) snprintf(rep, sizeof rep, "error what is '%s'?", p);
        reply(rep); any = true; p = e + 1;
    }
    bn -= p - buf; memmove(buf, p, bn); return any;
}
static u64 wall(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1000000000ull + t.tv_nsec; }

int main(int argc, char **argv) {
    if (argc < 5) { fprintf(stderr, "usage: world MACHINE.conf SHM CONTROL.sock EVENTS.jsonl [speed]\n"); return 2; }
    double speed = argc > 5 ? atof(argv[5]) : 0;
    signal(SIGPIPE, SIG_IGN);
    evf = fopen(argv[4], "w"); if (!evf) { perror(argv[4]); return 3; }
    int fd = open(argv[2], O_RDWR | O_CREAT | O_TRUNC | O_CLOEXEC, 0600); if (fd < 0 || ftruncate(fd, sizeof *V)) { perror(argv[2]); return 3; }
    V = mmap(NULL, sizeof *V, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0); V->now = VT_BASE;
    struct sockaddr_un sa = { .sun_family = AF_UNIX }; snprintf(sa.sun_path, sizeof sa.sun_path, "%s", argv[3]); unlink(argv[3]);
    lsock = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0); if (bind(lsock, (void *)&sa, sizeof sa) || listen(lsock, 1)) { perror(argv[3]); return 3; }
    load(argv[1]);
    for (int i = 0; i < nmcu; i++) mcus[i]->reset(mcus[i]);
    printf("ready\n"); fflush(stdout);
    u64 w0 = wall(), quiet_since = wall(), last_flush = 0, barriers = 0; bool started = false;
    while (!quit_) {
        u64 dl; int n; u32 b = V->bell;
        if (!quiet(&dl, &n) || (!started && !n)) {
            if (started && !n) { }                                         // everybody has left: the driver's socket will close
            u64 q = wall() - quiet_since;
            if (q > 2000000000ull) reap();
            if (q > 120000000000ull) { ev_fault_now("simulator", "a host program did not come to rest for two minutes"); break; }
            bell_wait(b, 2000000); if (!n) control();
            continue;
        }
        started = true; quiet_since = wall(); barriers++;
        bool any = control(); if (quit_) break;
        for (int i = 0; i < nmcu; i++) usb_service(mcus[i]);
        if (any) { tell(); continue; }
        if (speed > 0) { u64 due = w0 + (u64)(world_ns / speed), w = wall(); if (due > w) { u64 d = due - w; struct timespec t = { 0, d > 3000000 ? 3000000 : d }; nanosleep(&t, NULL); if (d > 3000000) { fflush(evf); atomic_fetch_add(&V->act, 1); tell(); continue; } } }
        u64 goal = dl == NEVER ? world_ns + 50000000 : dl - VT_BASE; if (goal < world_ns) goal = world_ns;
        if (speed > 0 && goal > world_ns + 5000000) goal = world_ns + 5000000;
        while (world_ns < goal) {
            u64 t = goal; if (t > world_ns + 5000000) t = world_ns + 5000000;      // devices are looked at every 5 ms at least
            if (nmcu > 1 && t > world_ns + 200000) t = world_ns + 200000;
            cpu_stop = false; bool stop = false;
            for (int i = 0; i < nmcu; i++) {
                MCU *m = mcus[i]; cpu_stop = false; u64 cy = ns_cyc(m, t) + 1;
                cpu_run(&m->c, cy);
                if (cpu_stop) { stop = true; u64 at = mcu_ns(m); if (at < t && at > world_ns) t = at; }
                if (m->c.halted) { ev_fault(m, "simulator", "the simulated processor stopped: %s", m->c.why); quit_ = true; }
                if (m->c.reset_req) { m->c.reset_req = false; m->resets++; ev_open("serial"); ev_str("board", m->name); ev_str("text", "board reset"); ev_close(); dev_mcu_reset(m); m->reset(m); }
            }
            world_ns = t; dev_tick(world_ns);
            if (stop || quit_) break;
        }
        atomic_store(&V->now, VT_BASE + world_ns);
        if (world_ns - last_flush > 500000000) { fflush(evf); last_flush = world_ns; }
        tell();
    }
    char out[8192]; FILE *f = fmemopen(out, sizeof out, "w"); fprintf(f, "{\"t\":%.6f,\"barriers\":%llu,\"boards\":{", evtime(), (unsigned long long)barriers);
    for (int i = 0; i < nmcu; i++) fprintf(f, "%s\"%s\":{\"instructions\":%llu,\"resets\":%d,\"usb_in\":%llu,\"usb_out\":%llu,\"halted\":\"%s\"}", i ? "," : "", mcus[i]->name, (unsigned long long)mcus[i]->c.insns, mcus[i]->resets, (unsigned long long)mcus[i]->rx_bytes, (unsigned long long)mcus[i]->tx_bytes, mcus[i]->c.halted ? mcus[i]->c.why : "");
    fprintf(f, "},"); dev_state(f); fprintf(f, "}"); fclose(f);
    fclose(evf); if (ctl >= 0) fcntl(ctl, F_SETFL, 0);
    reply(out); V->stop = 1; tell(); for (int i = 0; i < nmcu; i++) usb_attach(mcus[i], false);
    return 0;
}
