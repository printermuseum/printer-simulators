// LD_PRELOAD for the unmodified host programs: gives them the virtual clock of vt.h.
//   poll/ppoll/epoll_wait/sleep  wait in virtual time
//   CLOCK_MONOTONIC_RAW          is the virtual clock (Klipper reads only this one)
//   pthread_cond_wait, sem_wait  is counted as "waiting", so the world knows when all is quiet
// SIMTIME_LINUXMCU=1 also gives CLOCK_MONOTONIC and timer_settime, for Klipper's Linux process MCU.
#define _GNU_SOURCE
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <linux/futex.h>
#include <poll.h>
#include <pthread.h>
#include <semaphore.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/epoll.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>
#include "vt.h"
#undef sem_wait

static vt_shm *V; static int linuxmcu; static pthread_key_t key;
static __thread vt_slot *me; static __thread int provisional; static __thread uint64_t mine;
static uint64_t alarm_at = UINT64_MAX;
#define REAL(ret, name, ...) static ret (*real_##name)(__VA_ARGS__)
REAL(int, pthread_cond_wait, pthread_cond_t *, pthread_mutex_t *);
REAL(int, pthread_cond_timedwait, pthread_cond_t *, pthread_mutex_t *, const struct timespec *);
REAL(int, pthread_cond_signal, pthread_cond_t *);
REAL(int, pthread_cond_broadcast, pthread_cond_t *);
REAL(int, pthread_create, pthread_t *, const pthread_attr_t *, void *(*)(void *), void *);
REAL(int, sem_wait, sem_t *);
REAL(int, sem_post, sem_t *);
REAL(int, epoll_wait, int, struct epoll_event *, int, int);

static int sys_poll(struct pollfd *f, nfds_t n) { struct timespec z = { 0, 0 }; int r = syscall(SYS_ppoll, f, n, &z, NULL, 0); return r; }
static int sys_clock(clockid_t c, struct timespec *t) { return syscall(SYS_clock_gettime, c, t); }
static void wake(_Atomic uint32_t *w) { syscall(SYS_futex, w, FUTEX_WAKE, INT_MAX, NULL, NULL, 0); }
static void waitw(_Atomic uint32_t *w, uint32_t v, long ns) { struct timespec t = { 0, ns }; syscall(SYS_futex, w, FUTEX_WAIT, v, &t, NULL, 0); }
static void ring(void) { atomic_fetch_add(&V->bell, 1); wake(&V->bell); }
static void bump(void) { atomic_fetch_add(&V->act, 1); atomic_fetch_add(&V->gate, 1); wake(&V->gate); }

static vt_slot *claim(void) {
    for (int i = 0; i < VT_SLOTS; i++) { uint32_t f = VT_FREE; if (atomic_compare_exchange_strong(&V->slot[i].state, &f, VT_RUN)) { V->slot[i].pid = getpid(); return &V->slot[i]; } }
    fprintf(stderr, "simtime: too many threads\n"); abort();
}
static void drop(void *p) { vt_slot *s = p; if (!s) return; bump(); atomic_store(&s->state, VT_FREE); me = NULL; ring(); }
static void join(void) { if (!me) { me = claim(); pthread_setspecific(key, me); } provisional = 0; }

__attribute__((constructor)) static void init(void) {
#define L(n) real_##n = dlsym(RTLD_NEXT, #n)
    L(pthread_cond_wait); L(pthread_cond_timedwait); L(pthread_cond_signal); L(pthread_cond_broadcast); L(pthread_create); L(sem_wait); L(sem_post); L(epoll_wait);
    const char *f = getenv("SIMTIME_SHM"), *p = getenv("SIMTIME_PID"); char b[16];
    if (!f) return;
    if (p && atoi(p) != getpid()) return;               // a child (compiler, git, ...): not part of the simulation
    snprintf(b, sizeof b, "%d", getpid()); setenv("SIMTIME_PID", b, 1);
    int fd = open(f, O_RDWR | O_CLOEXEC); if (fd < 0) { perror(f); _exit(9); }
    V = mmap(NULL, sizeof *V, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0); close(fd);
    if (V == MAP_FAILED) { perror("simtime"); _exit(9); }
    linuxmcu = getenv("SIMTIME_LINUXMCU") != NULL;
    pthread_key_create(&key, drop);
    for (int i = 0; i < VT_SLOTS; i++) if (V->slot[i].state != VT_FREE && V->slot[i].pid == getpid()) V->slot[i].state = VT_FREE;   // after execv
    join();
}
__attribute__((destructor)) static void fini(void) {
    if (V) for (int i = 0; i < VT_SLOTS; i++) if (V->slot[i].state != VT_FREE && V->slot[i].pid == getpid()) V->slot[i].state = VT_FREE;
    if (V) ring();
}
static uint64_t vnow(void) {
    uint64_t n = atomic_load(&V->now);
    if (linuxmcu) { if (mine < n) mine = n; else mine += 300; return mine; }   // a program that spins on the clock must see it move
    return n;
}
// Wait until ready() gives non-zero or the virtual deadline has passed.
static int vwait(int (*ready)(void *), void *arg, uint64_t deadline) {
    int r = ready(arg); if (r) return r;
    if (!me || provisional) join();
    bump();
    for (;;) {
        uint32_t g = atomic_load(&V->gate), e = atomic_load(&V->epoch), a = atomic_load(&V->act);
        r = ready(arg);
        if (r || atomic_load(&V->now) >= deadline || V->stop) { atomic_store(&me->state, VT_RUN); if (V->stop) { struct timespec z = { 0, 5000000 }; syscall(SYS_nanosleep, &z, NULL); } return r; }
        atomic_store(&me->deadline, deadline); atomic_store(&me->seen_epoch, e); atomic_store(&me->seen_act, a);
        atomic_store(&me->state, VT_IDLE);
        ring();
        waitw(&V->gate, g, 20000000);
        atomic_store(&me->state, VT_RUN);
    }
}
static uint64_t after(int64_t ns) { return ns < 0 ? UINT64_MAX : atomic_load(&V->now) + ns; }

struct pa { struct pollfd *f; nfds_t n; };
static int pready(void *p) { struct pa *a = p; return sys_poll(a->f, a->n); }
// A program that asks again and again without waiting (klippy's idle loop was seen doing so when
// its garbage collection stayed due) would hold the clock for ever: after 300 such questions it waits 1 ms.
static int spins(int got) { static __thread uint64_t at; static __thread int n; uint64_t t = atomic_load(&V->now); if (got || t != at) { at = t; n = 0; return 0; } return ++n > 300; }
int poll(struct pollfd *f, nfds_t n, int ms) {
    if (!V) return syscall(SYS_poll, f, n, ms);
    struct pa a = { f, n };
    if (ms == 0) { int r = pready(&a); return spins(r) ? vwait(pready, &a, after(1000000)) : r; }
    return vwait(pready, &a, after(ms < 0 ? -1 : ms * 1000000ll));
}
int __poll_chk(struct pollfd *f, nfds_t n, int ms, size_t l) { (void)l; return poll(f, n, ms); }
static void fire_alarm(void) { struct sigaction s; alarm_at = UINT64_MAX; sigaction(SIGALRM, NULL, &s); if (s.sa_handler > SIG_IGN) s.sa_handler(SIGALRM); }
int ppoll(struct pollfd *f, nfds_t n, const struct timespec *t, const sigset_t *m) {
    if (!V) return syscall(SYS_ppoll, f, n, t, m, _NSIG / 8);
    struct pa a = { f, n }; uint64_t d = after(t ? t->tv_sec * 1000000000ll + t->tv_nsec : -1);
    if (linuxmcu) {
        if (alarm_at > vnow()) { int r = vwait(pready, &a, alarm_at < d ? alarm_at : d); if (r > 0) return r; if (alarm_at > atomic_load(&V->now)) return r; }
        fire_alarm(); errno = EINTR; return -1;
    }
    return vwait(pready, &a, d);
}
int __ppoll_chk(struct pollfd *f, nfds_t n, const struct timespec *t, const sigset_t *m, size_t l) { (void)l; return ppoll(f, n, t, m); }
struct ea { int fd; struct epoll_event *e; int n; };
static int eready(void *p) { struct ea *a = p; return real_epoll_wait(a->fd, a->e, a->n, 0); }
int epoll_wait(int fd, struct epoll_event *e, int n, int ms) {
    if (!V) return real_epoll_wait(fd, e, n, ms);
    struct ea a = { fd, e, n };
    if (ms == 0) { int r = eready(&a); return spins(r) ? vwait(eready, &a, after(1000000)) : r; }
    return vwait(eready, &a, after(ms < 0 ? -1 : ms * 1000000ll));
}
static int never(void *p) { (void)p; return 0; }
int clock_nanosleep(clockid_t c, int flags, const struct timespec *t, struct timespec *rem) {
    if (!V) return syscall(SYS_clock_nanosleep, c, flags, t, rem) ? errno : 0;
    int64_t ns = t->tv_sec * 1000000000ll + t->tv_nsec;
    if (flags & TIMER_ABSTIME) { struct timespec n; sys_clock(c, &n); ns -= n.tv_sec * 1000000000ll + n.tv_nsec; }
    vwait(never, NULL, after(ns < 0 ? 0 : ns)); return 0;
}
int nanosleep(const struct timespec *t, struct timespec *rem) { return clock_nanosleep(CLOCK_MONOTONIC, 0, t, rem); }
int usleep(useconds_t us) { struct timespec t = { us / 1000000, us % 1000000 * 1000 }; return nanosleep(&t, NULL); }
int clock_gettime(clockid_t c, struct timespec *t) {
    if (!V || !(c == CLOCK_MONOTONIC_RAW || (linuxmcu && c == CLOCK_MONOTONIC))) return sys_clock(c, t);
    uint64_t n = vnow(); t->tv_sec = n / 1000000000; t->tv_nsec = n % 1000000000; return 0;
}
int timer_create(clockid_t c, struct sigevent *e, timer_t *t) { if (!linuxmcu) { int (*r)(clockid_t, struct sigevent *, timer_t *) = dlsym(RTLD_NEXT, "timer_create"); return r(c, e, t); } *t = (timer_t)1; return 0; }
int timer_settime(timer_t t, int f, const struct itimerspec *n, struct itimerspec *o) {
    if (!linuxmcu) { int (*r)(timer_t, int, const struct itimerspec *, struct itimerspec *) = dlsym(RTLD_NEXT, "timer_settime"); return r(t, f, n, o); }
    alarm_at = n->it_value.tv_sec * 1000000000ull + n->it_value.tv_nsec; return 0;
}
// Only Klipper's own C helper waits for work this way; Python's interpreter lock uses it too and is left alone.
static int from_helper(void *ret) {
    static __thread uintptr_t lo; uintptr_t a = (uintptr_t)ret; if (lo && a - lo < 0x100000) return 1;
    Dl_info d; if (dladdr(ret, &d) && d.dli_fname && strstr(d.dli_fname, "c_helper")) { lo = (uintptr_t)d.dli_fbase; return 1; } return 0;
}
int pthread_cond_wait(pthread_cond_t *c, pthread_mutex_t *m) {
    if (!V || !from_helper(__builtin_return_address(0))) return real_pthread_cond_wait(c, m);
    if (!me || provisional) join();
    atomic_store(&me->cond, (uint64_t)(uintptr_t)c); atomic_store(&me->state, VT_COND);
    bump(); ring();
    for (;;) {
        struct timespec t; sys_clock(CLOCK_REALTIME, &t); t.tv_nsec += 5000000; if (t.tv_nsec >= 1000000000) { t.tv_sec++; t.tv_nsec -= 1000000000; }
        real_pthread_cond_timedwait(c, m, &t);
        if (atomic_load(&me->state) == VT_RUN || V->stop) { atomic_store(&me->state, VT_RUN); return 0; }
    }
}
static void signalled(pthread_cond_t *c) {
    for (int i = 0; i < VT_SLOTS; i++) { vt_slot *s = &V->slot[i]; uint32_t w = VT_COND;
        if (s->pid == getpid() && s->cond == (uint64_t)(uintptr_t)c) atomic_compare_exchange_strong(&s->state, &w, VT_RUN); }
}
int pthread_cond_signal(pthread_cond_t *c) { if (!V) return real_pthread_cond_signal(c); signalled(c); return real_pthread_cond_broadcast(c); }
int pthread_cond_broadcast(pthread_cond_t *c) { if (V) signalled(c); return real_pthread_cond_broadcast(c); }
// A Python thread that waits for work (klippy reads print files, writes its log and saves variables in such threads) counts as
// waiting only until somebody posts: from then on it works, and the clock stands still until it waits again.
int sem_wait(sem_t *s) {
    if (!V || !provisional || !me) return real_sem_wait(s);
    if (!sem_trywait(s)) return 0;
    for (;;) {
        atomic_store(&me->cond, (uint64_t)(uintptr_t)s); atomic_store(&me->state, VT_COND);
        if (!sem_trywait(s)) { atomic_store(&me->state, VT_RUN); return 0; }        // posted just before it was marked as waiting
        bump(); ring();
        do {
            struct timespec t; sys_clock(CLOCK_REALTIME, &t); t.tv_nsec += 20000000; if (t.tv_nsec >= 1000000000) { t.tv_sec++; t.tv_nsec -= 1000000000; }
            if (!sem_timedwait(s, &t)) { atomic_store(&me->state, VT_RUN); return 0; }
            if (V->stop) { atomic_store(&me->state, VT_RUN); return real_sem_wait(s); }
        } while (atomic_load(&me->state) == VT_COND);                               // else: posted, but another thread took it
    }
}
int sem_post(sem_t *s) { if (V) signalled((pthread_cond_t *)s); return real_sem_post(s); }
struct tr { void *(*fn)(void *); void *arg; vt_slot *s; };
static void *tramp(void *p) {
    struct tr t = *(struct tr *)p; free(p); me = t.s; provisional = 1; pthread_setspecific(key, me); return t.fn(t.arg);
}
int pthread_create(pthread_t *t, const pthread_attr_t *a, void *(*fn)(void *), void *arg) {
    if (!V) return real_pthread_create(t, a, fn, arg);
    struct tr *x = malloc(sizeof *x); x->fn = fn; x->arg = arg; x->s = claim();
    int r = real_pthread_create(t, a, tramp, x); if (r) { x->s->state = VT_FREE; free(x); } return r;
}

/* Files outside the simulation. klippy's temperature_host reads the computer's own temperature: it gets a fixed 45 C.
   Klipper's Linux process MCU must never reach a real device: /dev/spidev* becomes a simulated ADXL345, every other
   path in /dev (GPIO, I2C, PWM, watchdog) does not exist. */
#include <stdarg.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <linux/spi/spidev.h>
static int spi_fd = -1; static uint8_t adxl[64];
static int guard(const char *p, const char **real) {
    if (!V) return 0;
    if (!linuxmcu) { const char *f = getenv("SIMTIME_HOSTTEMP"); if (f && !strncmp(p, "/sys/class/thermal/", 19)) *real = f; return 0; }
    if (!strncmp(p, "/sys/class/pwm", 14)) { errno = ENOENT; return -1; }
    if (strncmp(p, "/dev/", 5) || !strncmp(p, "/dev/pt", 7) || !strcmp(p, "/dev/null") || !strcmp(p, "/dev/tty")) return 0;
    if (!strncmp(p, "/dev/spidev", 11)) { *real = "/dev/null"; return 1; }
    errno = ENOENT; return -1;
}
// Every other program of a run (klippy, the driver, what they start) may open the run's own serial ports and nothing else that
// is a device: no terminal, serial port, USB device or disk of this computer, under whatever name. Second wall; the first is
// the /dev of its own that engines/klipper.py gives the run where the system allows it.
static int foreign(int dir, const char *p) {
    static __thread int busy; const char *l = getenv("SIMTIME_PORTS"); struct stat s, o; if (!l || busy) return 0;
    busy = 1; int e = errno, bad = !fstatat(dir, p, &s, 0) && (S_ISCHR(s.st_mode) || S_ISBLK(s.st_mode)); busy = 0; errno = e;
    if (!bad) return 0;
    unsigned j = major(s.st_rdev), n = minor(s.st_rdev);
    if (S_ISCHR(s.st_mode) && ((j == 1 && (n == 3 || n == 5 || n == 7 || n == 8 || n == 9)) || (j == 5 && n == 2))) return 0;     // null zero full random urandom, ptmx
    while (*l) { char b[PATH_MAX]; int k = strcspn(l, ":"); snprintf(b, sizeof b, "%.*s", k, l); l += k + (l[k] == ':');
        if (!stat(b, &o) && o.st_rdev == s.st_rdev && o.st_dev == s.st_dev && S_ISCHR(o.st_mode)) return 0; }
    fprintf(stderr, "simtime: refused to open %s\n", p); errno = EACCES; return 1;
}
static int do_openat(int dir, const char *p, int fl, int mode) {
    const char *r = p; int g = guard(p, &r); if (g < 0 || (!linuxmcu && foreign(dir, r))) return -1;
    int fd = syscall(SYS_openat, dir, r, fl, mode); if (g == 1) spi_fd = fd; return fd;
}
static int do_open(const char *p, int fl, int mode) { return do_openat(AT_FDCWD, p, fl, mode); }
#define MODE int mode = 0; if (fl & (O_CREAT | O_TMPFILE)) { va_list a; va_start(a, fl); mode = va_arg(a, int); va_end(a); }
int open(const char *p, int fl, ...) { MODE return do_open(p, fl, mode); }
int open64(const char *p, int fl, ...) { MODE return do_open(p, fl, mode); }
int openat(int d, const char *p, int fl, ...) { MODE return do_openat(d, p, fl, mode); }
int openat64(int d, const char *p, int fl, ...) { MODE return do_openat(d, p, fl, mode); }
int __open_2(const char *p, int fl) { return do_open(p, fl, 0); }
int __open64_2(const char *p, int fl) { return do_open(p, fl, 0); }
int ioctl(int fd, unsigned long q, ...) {
    va_list a; va_start(a, q); void *arg = va_arg(a, void *); va_end(a);
    if (fd < 0 || fd != spi_fd) return syscall(SYS_ioctl, fd, q, arg);
    if (_IOC_NR(q) != 0) return 0;                                      // mode, speed
    struct spi_ioc_transfer *t = arg; uint8_t *tx = (uint8_t *)(uintptr_t)t->tx_buf, *rx = (uint8_t *)(uintptr_t)t->rx_buf; int r = tx[0] & 63;
    adxl[0] = 0xe5; for (unsigned i = 1; i < t->len; i++, r = (r + 1) & 63) { if (tx[0] & 0x80) { if (rx) rx[i] = r == 0x39 ? 0 : adxl[r]; } else adxl[r] = tx[i]; }
    if (rx) rx[0] = 0;
    return t->len;
}
