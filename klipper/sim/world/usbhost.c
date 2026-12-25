// The USB host (what Linux' cdc_acm does): finds the board, configures it and connects the two
// bulk endpoints to a pseudo terminal. The link in m->link appears when the board has been
// configured and goes away when it leaves the bus, as /dev/serial/by-id does.
#define _GNU_SOURCE
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <poll.h>
#include <pty.h>
#include <termios.h>
#include <sys/stat.h>
#include "board.h"
static int usbdbg;      // print every packet: environment variable USBDBG
__attribute__((constructor)) static void dbg_init(void) { usbdbg = getenv("USBDBG") != NULL; }
enum { U_OFF, U_DEBOUNCE, U_RESET, U_CTRL, U_RUN };
static const struct { u8 s[8]; int in, len; u8 data[8]; } script[] = {
    { { 0x80, 6, 0, 1, 0, 0, 18, 0 }, 1, 18, { 0 } },       // device descriptor
    { { 0x00, 5, 7, 0, 0, 0, 0, 0 }, 0, 0, { 0 } },         // address 7
    { { 0x80, 6, 0, 2, 0, 0, 255, 0 }, 1, 255, { 0 } },     // configuration descriptor
    { { 0x00, 9, 1, 0, 0, 0, 0, 0 }, 0, 0, { 0 } },         // configuration 1
    { { 0x21, 0x20, 0, 0, 0, 0, 7, 0 }, 0, 7, { 0x90, 0xd0, 3, 0, 0, 0, 8 } },    // 250000 baud, 8N1
    { { 0x21, 0x22, 3, 0, 0, 0, 0, 0 }, 0, 0, { 0 } },      // DTR, RTS
};
#define NSCRIPT (int)(sizeof script / sizeof script[0])
static void later(MCU *m, double us) { cpu_set_event(&m->c, EV_USB, m->c.cyc + us_cyc(m, us)); }

static void close_pty(MCU *m) {
    if (m->pty >= 0) { close(m->pty); m->pty = -1; unlink(m->link); }
    m->host_open = false; m->oh = m->ot = 0;
}
static void open_pty(MCU *m) {
    int s; char name[128]; struct termios t;
    if (openpty(&m->pty, &s, name, NULL, NULL)) { perror("openpty"); exit(3); }
    tcgetattr(s, &t); cfmakeraw(&t); tcsetattr(s, TCSANOW, &t); close(s);
    fcntl(m->pty, F_SETFL, O_NONBLOCK); fcntl(m->pty, F_SETFD, FD_CLOEXEC);
    unlink(m->link); if (symlink(name, m->link)) { perror(m->link); exit(3); }
    cpu_stop = true;
}
void usb_attach(MCU *m, bool on) {
    if (on == m->attached) return;
    m->attached = on;
    if (!on) { close_pty(m); m->configured = false; m->ustate = U_OFF; cpu_set_event(&m->c, EV_USB, NEVER); cpu_stop = true; return; }
    m->ustate = U_DEBOUNCE; later(m, 100000);
}
void usb_kick(MCU *m) {
    if (m->ustate == U_CTRL || m->ustate == U_RUN) if (m->c.ev[EV_USB] == NEVER) later(m, 15);
}
static void ctrl(MCU *m) {
    u8 b[64]; int r, n = script[m->ustep].len, in = script[m->ustep].in;
    if (m->udata < 0) {                                             // setup stage
        memcpy(b, script[m->ustep].s, 8); r = m->usb_tok(m, TOK_SETUP, 0, b, 8);
        if (r == 8) { m->udata = 0; m->utries = 0; }
    } else if (in && m->udata < 1000) {                             // data to the host
        r = m->usb_tok(m, TOK_IN, 0, b, 64);
        if (r > 0 && m->ustep == 2 && m->udata + r <= (int)sizeof m->desc) memcpy(m->desc + m->udata, b, r);
        if (r >= 0) { m->udata += r; m->utries = 0; if (r < 16 || m->udata >= n) m->udata = 1000; }
    } else if (!in && m->udata < n) {
        memcpy(b, script[m->ustep].data, n); r = m->usb_tok(m, TOK_OUT, 0, b, n);
        if (r >= 0) { m->udata = n; m->utries = 0; }
    } else {                                                        // status stage
        r = in ? m->usb_tok(m, TOK_OUT, 0, b, 0) : m->usb_tok(m, TOK_IN, 0, b, 64);
        if (r >= 0) { m->ustep++; m->udata = -1; m->utries = 0; }
    }
    if (r == -2 || ++m->utries > 20000) {
        ev_fault(m, "usb", "the board did not answer USB request %d (%s)", m->ustep, r == -2 ? "stall" : "no answer");
        m->ustate = U_DEBOUNCE; later(m, 1e6); return;
    }
    if (m->ustep == 3 && m->udata < 0)                                // the bulk endpoints, from the configuration descriptor
        for (int i = 0; i + 4 <= (int)sizeof m->desc && m->desc[i]; i += m->desc[i]) if (m->desc[i + 1] == 5 && (m->desc[i + 3] & 3) == 2) { if (m->desc[i + 2] & 128) m->ep_in = m->desc[i + 2] & 15; else m->ep_out = m->desc[i + 2]; }
    if (m->ustep == NSCRIPT) { m->ustate = U_RUN; m->configured = true; open_pty(m); later(m, 50); return; }
    later(m, 40);
}
void usb_event(MCU *m) {
    u8 b[64]; int r;
    switch (m->ustate) {
    case U_DEBOUNCE: m->usb_bus_reset(m); m->ustate = U_RESET; m->ustep = 0; m->udata = -1; m->utries = 0; later(m, 20000); return;
    case U_RESET: m->ustate = U_CTRL; ctrl(m); return;
    case U_CTRL: ctrl(m); return;
    case U_RUN: {
        int more = 0;
        if (m->oh != m->ot) {
            int n = 0; while (n < 64 && m->oh + n != m->ot) { b[n] = m->outq[(m->oh + n) & 65535]; n++; }
            r = m->usb_tok(m, TOK_OUT, m->ep_out, b, n);
            if (usbdbg) fprintf(stderr, "%.6f OUT %d -> %d\n", mcu_ns(m) / 1e9, n, r);
            if (r == n) { m->oh += n; m->tx_bytes += n; }
            more = m->oh != m->ot;
        }
        if (m->host_open) {
            r = m->usb_tok(m, TOK_IN, m->ep_in, b, 64);
            if (usbdbg && r >= 0) fprintf(stderr, "%.6f IN %d\n", mcu_ns(m) / 1e9, r);
            if (r > 0) { if (write(m->pty, b, r) != r) ev_fault(m, "usb", "the host does not read its serial port"); m->rx_bytes += r; cpu_stop = true; }
            if (r >= 0) more = 1;
        }
        if (more) later(m, 50);
    } }
}
bool usb_service(MCU *m) {
    if (m->pty < 0) return false;
    struct pollfd p = { m->pty, POLLIN, 0 }; poll(&p, 1, 0);
    bool open = !(p.revents & POLLHUP), any = false;
    if (open != m->host_open) { m->host_open = open; if (!open) m->oh = m->ot = 0; else usb_kick(m); }
    if (open && (p.revents & POLLIN)) for (;;) {
        u8 b[4096]; u32 room = 65536 - (m->ot - m->oh); if (room < sizeof b) break;
        int r = read(m->pty, b, sizeof b); if (r <= 0) break;
        for (int i = 0; i < r; i++) m->outq[m->ot++ & 65535] = b[i];
        any = true;
    }
    if (any) usb_kick(m);
    return any;
}
