#ifndef WORLD_H
#define WORLD_H
#include "board.h"
#define MAXM 8
extern MCU *mcus[MAXM]; extern int nmcu;
extern FILE *evf;
double wsec(void);                              // virtual seconds since power on
void ev_open(const char *kind); void ev_num(const char *k, double v); void ev_str(const char *k, const char *v); void ev_close(void);
void ev_fault_now(const char *what, const char *msg);
// devices.c
typedef struct { char k[24], v[200]; } KV;
typedef struct { char type[24]; KV kv[48]; int n; } Line;
const char *kv(Line *l, const char *k, const char *def);
double kvf(Line *l, const char *k, double def);
void dev_add(Line *l);
void dev_finish(void);
void dev_tick(u64 ns);                          // regular bookkeeping, at least every 10 ms
bool dev_command(char *line, char *reply, int n);
void dev_state(FILE *f);
void dev_mcu_reset(MCU *m);
#endif
