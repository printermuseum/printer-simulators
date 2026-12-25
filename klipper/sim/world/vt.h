// Virtual time shared by the simulated world and the real host programs (klippy, the scenario
// driver, the Linux process MCU). The world is the only one that moves the clock, and only when
// every host thread is waiting for something. So a slow or busy computer changes nothing.
#ifndef VT_H
#define VT_H
#include <stdint.h>
#include <stdatomic.h>
#define VT_SLOTS 64
enum { VT_FREE, VT_RUN, VT_IDLE, VT_COND };
typedef struct {
    _Atomic uint32_t state, seen_epoch, seen_act; _Atomic int32_t pid; _Atomic uint64_t deadline; _Atomic uint64_t cond;
} vt_slot;
typedef struct {
    _Atomic uint64_t now;               // nanoseconds, starts at VT_BASE
    _Atomic uint32_t epoch;             // +1 whenever the world has done something
    _Atomic uint32_t act;               // +1 whenever a host thread goes from running to waiting
    _Atomic uint32_t gate;              // futex the waiting threads sleep on
    _Atomic uint32_t bell;              // futex the world sleeps on
    _Atomic uint32_t stop;
    vt_slot slot[VT_SLOTS];
} vt_shm;
#define VT_BASE 1000000000000ull
#endif
