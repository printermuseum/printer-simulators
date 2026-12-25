// What a microcontroller model offers to the rest: pins, analogue inputs, a USB device port.
#ifndef BOARD_H
#define BOARD_H
#include <stdio.h>
#include "cpu.h"
#define NPIN 160
typedef struct MCU MCU;
typedef struct Hook { void (*fn)(void *dev, int id, int level, u64 cyc); void *dev; int id, idle; struct Hook *next; } Hook;
typedef struct { u8 oe, out, mode; s8 pull; int last; Hook *hooks;       // mode: 0 gpio, 1 analogue, 2 peripheral
                 int (*in)(void *dev, int id, MCU *m); void *in_dev; int in_id;   // -1 = not driven
                 double (*adc)(void *dev, int id); void *adc_dev; int adc_id;     // 0..1 of the reference
                 void (*pwm)(void *dev, int id, double duty, u64 cyc); void *pwm_dev; int pwm_id; double duty; } Pin;
enum { TOK_SETUP, TOK_IN, TOK_OUT };
struct MCU {
    CPU c; int idx; char name[24], type[16], fw[512], link[512]; double hz, temp;
    Pin pin[NPIN]; int npin, port_bits;         // pins per port letter (16 or 32), 0 = gpioN names
    void (*reset)(MCU *);
    int (*usb_tok)(MCU *, int pid, int ep, u8 *buf, int len);   // bytes, -1 NAK, -2 STALL, -3 nothing there
    void (*usb_bus_reset)(MCU *);
    void (*pins_changed)(MCU *);
    // USB host side
    bool attached, configured, host_open; int ustate, ustep, udata, utries; u64 uat;
    int pty; u8 outq[65536]; u32 oh, ot; u64 rx_bytes, tx_bytes; int resets;
    u8 desc[96]; int ep_in, ep_out; u32 rng;
    void *p;
};
extern u64 world_ns;
static inline u64 mcu_ns(MCU *m) { return (u64)((double)m->c.cyc * (1e9 / m->hz)); }
static inline u64 ns_cyc(MCU *m, u64 ns) { return (u64)((double)ns * (m->hz / 1e9)); }
static inline u64 us_cyc(MCU *m, double us) { return (u64)(us * m->hz / 1e6); }
// pins
int pin_parse(MCU *m, const char *s);
const char *pin_name(MCU *m, int p);
void pin_update(MCU *m, int p);                 // after oe/out/pull/mode changed
int pin_read(MCU *m, int p);
void pin_hook(MCU *m, int p, int idle, void (*fn)(void *, int, int, u64), void *dev, int id);
void pin_duty(MCU *m, int p, double duty);      // hardware PWM on this pin
double pin_adc(MCU *m, int p);
int adc_code(MCU *m, double v, int max);
// usb host
void usb_attach(MCU *m, bool on);
void usb_kick(MCU *m);
void usb_event(MCU *m);
bool usb_service(MCU *m);                       // pty side, called while the host is quiet
void dev_uart_event(MCU *m);
// chips
void stm32f1_init(MCU *m); void rp2040_init(MCU *m); void sam4e_init(MCU *m); void stm32f4_init(MCU *m);
// SPI / I2C byte transfers go to whoever is attached
typedef struct { int (*spi)(void *dev, MCU *m, int bus, int mosi); void *spi_dev;
                 int (*i2c)(void *dev, MCU *m, int bus, int op, int v); void *i2c_dev; } Buses;   // i2c op: 0 start(addr<<1|rd) 1 write 2 read 3 stop; 0/1 return ack
extern Buses buses;
void ev_fault(MCU *m, const char *what, const char *fmt, ...);
void *xcalloc(size_t n);
int load_file(const char *path, u8 *dst, u32 max);
#endif
