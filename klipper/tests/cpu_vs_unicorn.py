"""Runs random instructions on this interpreter and on Unicorn (QEMU's ARM core) and compares.
Needs `pip install unicorn`; only a developer's test, the simulator itself does not use it."""
import ctypes, random, subprocess, sys, os, struct, tempfile
from unicorn import *
from unicorn.arm_const import *
here = os.path.dirname(os.path.abspath(__file__))
world = os.path.join(here, '..', 'sim', 'world')
tmp = tempfile.mkdtemp()
wrap = os.path.join(tmp, 'w.c')
open(wrap, 'w').write('''
#include "cpu.h"
#include <stdlib.h>
#include <string.h>
static u32 mr(CPU*c,u32 a,int s){(void)s;cpu_halt(c,"mmio %x",a);return 0;}
static void mw(CPU*c,u32 a,int s,u32 v){(void)s;(void)v;cpu_halt(c,"mmio %x",a);}
CPU*mk(int v7){CPU*c=calloc(1,sizeof*c);c->v7=v7;c->nprio_bits=4;c->rbase=0x20000000;c->rsize=0x10000;c->ram=calloc(1,0x10000);
 c->mmio_rd=mr;c->mmio_wr=mw;for(int i=0;i<EV_N;i++)c->ev[i]=NEVER;c->next_ev=NEVER;return c;}
int go(CPU*c,u32*r,u32*psr,u8*ram,int n){c->halted=0;cpu_stop=0;c->nact=0;c->irq_check=0;c->pend_svc=0;c->wfi=0;c->primask=0;c->basepri=0;c->faultmask=0;
 memcpy(c->r,r,64);cpu_set_xpsr(c,*psr);memcpy(c->ram,ram,0x10000);
 for(int i=0;i<n;i++)if(!cpu_step(c))return 0;
 memcpy(r,c->r,64);*psr=cpu_xpsr(c);memcpy(ram,c->ram,0x10000);return 1;}
const char*why(CPU*c){return c->why;}
''')
so = os.path.join(tmp, 'w.so')
subprocess.check_call(['gcc', '-O1', '-shared', '-fPIC', '-I', world, wrap, os.path.join(world, 'cpu.c'), '-o', so])
L = ctypes.CDLL(so); L.mk.restype = ctypes.c_void_p; L.why.restype = ctypes.c_char_p; L.why.argtypes = [ctypes.c_void_p]
L.go.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int]
R = [getattr(sys.modules['unicorn.arm_const'], 'UC_ARM_REG_R%d' % i) for i in range(13)] + [UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC]
N = int(sys.argv[1]) if len(sys.argv) > 1 else 200000
rnd = random.Random(int(sys.argv[2]) if len(sys.argv) > 2 else 1)
PC = 0x20001000

def unpredictable(a, b):
    'encodings whose result the ARM manual leaves open'
    rn, rd, rt, rm, S = a & 15, b >> 8 & 15, b >> 12, b & 15, a >> 4 & 1
    if a & 0xfe00 == 0xea00 or (a & 0xf800 == 0xf000 and not b & 0x8000 and not a & 0x200):
        op = a >> 5 & 15
        if rn == 13 or rd == 13 or (rd == 15 and not (S and op in (0, 4, 8, 13))): return True
        if rn == 15 and op not in (2, 3): return True
        return a & 0xfe00 == 0xea00 and rm in (13, 15)
    if a & 0xfa00 == 0xf200 and not b & 0x8000:
        lsb, x = (b >> 12 & 7) << 2 | b >> 6 & 3, b & 31; o = a >> 4 & 31
        return rd in (13, 15) or rn == 13 or (rn == 15 and o != 22) or (o == 22 and x < lsb) or (o in (20, 28) and lsb + x > 31)
    if a & 0xfe00 == 0xe800:
        if a & 0x40: return a & 0x120 == 0 or 13 in (rn, rt, rd) or 15 in (rn, rt, rd) or rt == rd or (a & 0x20 and rn in (rt, rd))
        return rn == 15 or bool(b >> rn & 1 and a & 0x20) or bool(b & 0x2000) or bin(b).count('1') < 2 or (not a & 16 and bool(b & 0x8000)) or b >> 14 == 3
    if a & 0xfe00 == 0xf800:
        if rt in (13, 15) or rn == 13 or (rn == 15 and not a & 16): return True
        if not a & 0x80 and rn != 15: return rm in (13, 15) if not b & 0x800 else bool(b & 0x100 and rn == rt)
        return False
    if a & 0xff00 == 0xfa00: return rd in (13, 15) or rm in (13, 15) or rn == 13 or (a & 0xf0 == 0xa0 and b & 0xf0 == 0x80) or (a & 0x80 and rn == 15) or (a & 0xd0 == 0x90 and rn != rm) or a & 0xf0 == 0xb0 and rn != rm
    if a & 0xff00 == 0xfb00:
        if 13 in (rn, rd, rt, rm) or 15 in (rn, rd, rm): return True
        return bool(a & 0x80 and (a >> 4 & 15 not in (9, 11)) and (rt == 15 or rt == rd))
    return False

def gen(v7):
    if not v7 or rnd.random() < 0.45:
        while 1:
            h = rnd.getrandbits(16)
            if h >> 11 >= 0x1d or h >> 8 in (0xbe, 0xdf, 0xde) or h & 0xffe8 == 0xb660 or h >> 8 == 0xbf: continue
            if not v7 and (h & 0xf500 == 0xb100): continue
            return struct.pack('<H', h)
    f = rnd.random()
    a, b = rnd.getrandbits(16), rnd.getrandbits(16)
    if f < .1: a = 0xe800 | a & 0x1ff
    elif f < .3: a = 0xea00 | a & 0x1ff; b &= 0x7fff
    elif f < .5: a = 0xf000 | a & 0x7ff; b &= 0x7fff
    elif f < .6: a = 0xf000 | a & 0x7ff; b |= 0x8000
    elif f < .75: a = 0xf800 | a & 0x1ff
    elif f < .87: a = 0xfa00 | a & 0xff; b |= 0xf000
    else: a = 0xfb00 | a & 0xff; b = b if rnd.random() < .6 else b & 0xff0f | rnd.choice([0, 0xf0, 0x10])
    return gen(v7) if unpredictable(a, b) else struct.pack('<HH', a, b)

for v7 in (1, 0):
    c = L.mk(v7)
    uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4 if v7 else UC_CPU_ARM_CORTEX_M0)
    uc.mem_map(0x20000000, 0x10000)
    clean = uc.context_save()
    ran = skipped = bad = undef = 0; badl = {}; ud = {}
    for i in range(N):
        code = gen(v7); it = 0
        if v7 and rnd.random() < .15 and len(code) == 2 | len(code):   # inside an IT block
            cc = rnd.randrange(14); it = 1; code = struct.pack('<H', 0xbf00 | cc << 4 | 8) + code
        regs = [rnd.choice([0x20000000 + rnd.randrange(0x2000, 0xE000) & ~3] * 3 + [ rnd.getrandbits(32), rnd.getrandbits(5), 0xffffffff, 0x80000000, 0x20004000 + rnd.randrange(64)]) for _ in range(13)]
        regs += [0x20008000 + 4 * rnd.randrange(64), 0x20003001, PC]
        psr = rnd.getrandbits(5) << 27 | 1 << 24
        ram = bytearray(rnd.randbytes(64) * 1024); ram[0x1000:0x1010] = b'\0\xbf' * 8; ram[0x1000:0x1000 + len(code)] = code
        uc.context_restore(clean); uc.mem_write(0x20000000, bytes(ram)); uc.ctl_remove_cache(0x20000000, 0x20010000)
        uc.reg_write(UC_ARM_REG_XPSR, psr)
        for r, v in zip(R[:15], regs): uc.reg_write(r, v)
        n = 1 + it
        try:
            uc.emu_start(PC | 1, PC + len(code), count=n); ok = True
        except UcError as e: ok = False
        ra = (ctypes.c_uint32 * 16)(*regs); pa = ctypes.c_uint32(psr); rb = (ctypes.c_uint8 * 0x10000).from_buffer(ram)
        mine = L.go(c, ra, ctypes.byref(pa), rb, n)
        if not ok or not mine:
            if ok and not mine:
                w = L.why(c).decode()
                if 'not modelled' in w: undef += 1; ud[code[-4:-2].hex() if len(code) >= 4 else code.hex()] = 1; k = 'undef ' + (code[-4:] if len(code) >= 4 else code).hex()
            skipped += 1; continue
        ran += 1
        ur = [uc.reg_read(r) for r in R]; up = uc.reg_read(UC_ARM_REG_XPSR)
        ur[13] &= ~3   # real cores ignore the two low bits of the stack pointer, QEMU keeps them
        same = ur[:15] == list(ra)[:15] and ur[15] & ~1 == ra[15] and (up ^ pa.value) & 0xf8000000 == 0 and uc.mem_read(0x20000000, 0x10000) == ram
        if not same:
            bad += 1; op = (code[2:] if it else code); k = op[:2][::-1].hex() + op[2:][::-1].hex()
            if len(badl) < 25:
                badl[k] = [(j, hex(x), hex(y)) for j, (x, y) in enumerate(zip(ur, ra)) if x != y] + [hex(up), hex(pa.value)] + [hex(v) for v in regs[:15]][:0]
    print('%s: %d instructions compared, %d different, %d not run by one of the two (%d of them not modelled here)' % ('ARMv7E-M' if v7 else 'ARMv6-M', ran, bad, skipped, undef))
    for k, v in badl.items(): print('  ', k, v)
    print('   first halfwords not modelled:', sorted({k[2:4] + k[0:2] for k in ud})[:40])
    if bad: sys.exit(1)
