// Cortex-M0+/M3/M4 (integer) interpreter: registers, exceptions, NVIC, SysTick, DWT.
#ifndef CPU_H
#define CPU_H
#include <stdint.h>
#include <stdbool.h>
typedef uint32_t u32; typedef uint64_t u64; typedef uint16_t u16; typedef uint8_t u8;
typedef int32_t s32; typedef int64_t s64; typedef int8_t s8;
#define NEVER (~0ull)
enum { EV_SYSTICK, EV_USB, EV_TIMER, EV_WDT, EV_DEV, EV_N };

typedef struct CPU CPU;
struct CPU {
    u32 r[16];              // r[15] = address of the next instruction
    u32 n, z, c, v, q, ge;  // flags, each 0 or 1 (z: 1 = zero)
    u32 it;                 // ITSTATE
    u32 primask, basepri, faultmask, ipsr, control, psp;
    int v7;                 // 0 = ARMv6-M (Cortex-M0+), 1 = ARMv7-M
    u64 cyc;                // clock cycles since power on
    u64 insns;
    u64 ev[EV_N], next_ev;  // absolute cycle of each timed event
    bool wfi, reset_req, halted;
    char why[160];          // why it halted
    // exclusive monitor
    u32 ex_addr; bool ex_valid;
    // NVIC
    u32 vtor; int nprio_bits;
    u32 en[8], pend[8], line[8]; u8 prio[256];   // prio[] is indexed by exception number
    bool pend_systick, pend_pendsv, pend_svc;
    int act[16], nact;                  // stack of active exceptions
    bool irq_check, irq_delay;
    // SysTick, DWT
    u32 st_ctrl, st_load; u64 st_start; bool st_run, st_flag; u32 st_reload;
    u64 dwt_base; u32 dwt_ctrl, demcr; u32 scr, ccr;
    // memory
    u8 *flash; u32 fbase, fsize;
    u8 *ram; u32 rbase, rsize;
    u32 (*mmio_rd)(CPU *, u32 a, int sz);
    void (*mmio_wr)(CPU *, u32 a, int sz, u32 v);
    void (*on_event)(CPU *, int ev);
    int (*rom_call)(CPU *, u32 pc);     // code below 0x4000 on the RP2040
    void *board;
};
void cpu_reset(CPU *c, u32 vectors);
void cpu_run(CPU *c, u64 until);        // returns early when stop is set
extern bool cpu_stop;                   // set by a device: "the host must see this now"
void cpu_set_event(CPU *c, int ev, u64 at);
void cpu_irq(CPU *c, int irq, bool level);  // pend (true) or unpend external interrupt
void cpu_line(CPU *c, int irq, bool level); // level-sensitive request line of a peripheral
void cpu_halt(CPU *c, const char *fmt, ...);
int cpu_step(CPU *c);                   // one instruction (used by the tests)
u32 cpu_xpsr(CPU *c);
void cpu_set_xpsr(CPU *c, u32 x);
u32 cpu_rd(CPU *c, u32 a, int sz);
void cpu_wr(CPU *c, u32 a, int sz, u32 v);
#endif
