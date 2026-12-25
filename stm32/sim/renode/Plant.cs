// The parts around the processor, for Renode: motors on their drivers, end switches, heater pins, the serial lines, and
// the STM32F1 blocks Renode has no usable model of (RCC, FLASH, ADC, timers, pins, DMA, SDIO). Physics of heat is NOT here: sim/physics.py does it,
// from the on-time this file measures, and gives the ADC back a ratio.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.UART;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public class SimAxis
    {
        public long Pos, Min, Max, Lost; public bool Dir, En, Step, BothEdges, Fwd, EnLow, HasStop, StopHigh; public int Out = -1; public long StopAt; public bool StopAtMax;
        public string Fault = ""; public int Hit; public long Edges;
    }

    // inputs: axis n: 4n step, 4n+1 dir, 4n+2 enable; 40+h: heater/fan pins.  outputs: any number, used for switches and fixed levels
    public class SimPlant : IDoubleWordPeripheral, IKnownSize, IGPIOReceiver, INumberedGPIOOutput
    {
        public SimPlant(IMachine machine)
        {
            this.machine = machine;
            var d = new Dictionary<int, IGPIO>(); for(var i = 0; i < 64; i++) d[i] = new GPIO(); Connections = d;
            for(var i = 0; i < 8; i++) ax[i] = new SimAxis();
        }
        public long Size => 0x100;
        public IReadOnlyDictionary<int, IGPIO> Connections { get; }
        public uint ReadDoubleWord(long offset) => 0;
        public void WriteDoubleWord(long offset, uint value) { }
        public void Reset() { }
        private ulong Now => machine.ElapsedVirtualTime.TimeElapsed.Ticks;

        public void Axis(int n, long min, long max, long start, bool forwardLevel, bool enableLow)
        { var a = ax[n]; a.Min = min; a.Max = max; a.Pos = start; a.Fwd = forwardLevel; a.EnLow = enableLow; a.En = false; used = Math.Max(used, n + 1); }
        public void Stop(int n, int output, long at, bool atMax, bool highWhenClosed, string fault)
        { var a = ax[n]; a.HasStop = true; a.Out = output; a.StopAt = at; a.StopAtMax = atMax; a.StopHigh = highWhenClosed; a.Fault = fault == "none" ? "" : fault; Switch(a, true); }
        public void Level(int output, bool high) { Connections[output].Set(high); }

        public void OnGPIO(int n, bool v)
        {
            if(n >= 52) { line[n - 52]?.Level(v); return; }
            if(n >= 48) { Wire(n - 48, v); return; }
            if(n >= 40) { Heater(n - 40, v); return; }
            var a = ax[n / 4];
            switch(n % 4)
            {
            case 1: a.Dir = v; break;
            case 2: a.En = v != a.EnLow; break;
            case 0:
                if(v != a.Step && (v || a.BothEdges) && a.En)
                {
                    a.Edges++;
                    var p = a.Pos + (a.Dir == a.Fwd ? 1 : -1);
                    if(p < a.Min) { a.Lost++; a.Hit = -1; } else if(p > a.Max) { a.Lost++; a.Hit = 1; } else { a.Pos = p; if(a.HasStop) Switch(a, false); }
                }
                a.Step = v; break;
            }
        }
        private bool Closed(SimAxis a) => a.StopAtMax ? a.Pos >= a.StopAt : a.Pos <= a.StopAt;
        private void Switch(SimAxis a, bool force)
        {
            var c = Closed(a); if(a.Fault == "dead") c = false; if(a.Fault == "inverted") c = !c;
            var level = c == a.StopHigh; if(force || Connections[a.Out].IsSet != level) Connections[a.Out].Set(level);
        }
        private void Heater(int h, bool v)
        { var t = Now; if(on[h]) onTime[h] += t - since[h]; since[h] = t; on[h] = v; }

        // ---- EEPROM chip on two wires (24C16: address in the device byte; 24C32 and up: two address bytes). Inputs 48 SCL, 49 SDA; output 40 SDA.
        public void EepromLoad(string file) { var b = System.IO.File.ReadAllBytes(file); Array.Copy(b, mem, Math.Min(b.Length, mem.Length)); }
        public void EepromSave(string file) { System.IO.File.WriteAllBytes(file, mem); }
        public void Eeprom(int size, bool twoBytes) { mem = new byte[size]; for(var i = 0; i < size; i++) mem[i] = 0xFF; wide = twoBytes; Connections[40].Set(true); }
        private void Wire(int n, bool v)
        {
            if(mem == null) return;
            if(n == 1)
            {
                if(v != sda && scl) { if(!v) { bits = 0; sh = 0; phase = 1; reading = false; Connections[40].Set(true); } else { phase = 0; Connections[40].Set(true); } }
                sda = v; return;
            }
            if(v == scl) return; scl = v; if(phase == 0) return;
            if(v)
            {
                if(bits < 8) { if(!reading) sh = sh << 1 | (sda ? 1 : 0); bits++; }
                else { if(reading && sda) phase = 0; bits = 9; }                 // ninth clock: master's "no more" ends a read
                return;
            }
            if(bits == 8 && !reading)
            {
                var b = sh & 255; sh = 0; var ok = true;
                if(phase == 1) { ok = (b & 0xF0) == 0xA0; nextRead = (b & 1) != 0; if(!wide && ok && !nextRead) at = (at & 0xFF) | (b >> 1 & 7) << 8; phase = nextRead ? 4 : wide ? 2 : 3; }
                else if(phase == 2) { at = b << 8; phase = 3; }
                else if(phase == 3) { at = wide ? (at & 0xFF00) | b : (at & 0x700) | b; phase = 5; }
                else if(phase == 5) { mem[at % mem.Length] = (byte)b; at++; EepromWrites++; }
                if(!ok) phase = 0; Connections[40].Set(!ok); return;
            }
            if(bits == 8 && reading) { Connections[40].Set(true); return; }       // master answers now
            if(bits == 9) { bits = 0; Connections[40].Set(true); if(phase == 4) reading = true; }
            if(reading && phase == 4) { if(bits == 0) { sh = mem[at % mem.Length]; at++; } Connections[40].Set((sh >> 7 - bits & 1) != 0); }
        }
        public int EepromWrites { get; private set; }
        private byte[] mem; private bool wide, scl, sda, reading, nextRead; private int bits, sh, phase, at;

        // ---- serial lines
        public void Uart(int n, IUART u) { uart[n] = u; rx[n] = new StringBuilder(); u.CharReceived += b => { lock(rx) rx[n].Append(b.ToString("x2")); }; }
        public void Send(int n, string hex) { for(var i = 0; i + 1 < hex.Length; i += 2) uart[n].WriteChar(Convert.ToByte(hex.Substring(i, 2), 16)); }

        // ---- TMC2209 motor drivers. They answer every read and keep what is written. Axis of the driver at address a: axes[a]
        // four on one hardware serial line
        public void Tmc(IUART u) { var f = Driver(new[] { 0, 2, 1, 3 }); u.CharReceived += b => { var o = f(b); if(o != null) foreach(var x in o) u.WriteChar(x); }; }
        // each on a line of its own that the firmware switches bit by bit. Input 52+n, output 52+n. The address is not checked: only one driver hears it
        public void TmcLine(int n, int axis, int baud) { line[n] = new SoftLine(machine, baud, Driver(new[] { axis, axis, axis, axis }), v => Connections[52 + n].Set(v)); }
        private Func<byte, byte[]> Driver(int[] axes)
        {
            var q = new List<byte>(); var regs = new uint[4, 128]; var count = new byte[4];
            for(var i = 0; i < 4; i++) { regs[i, 0x06] = 0x21000000; regs[i, 0x6F] = 0x80000000; regs[i, 1] = 1; }
            return b =>
            {
                q.Add(b); while(q.Count > 0 && (q[0] & 0x0F) != 5) q.RemoveAt(0);
                if(q.Count < 3) return null;
                var w = (q[2] & 0x80) != 0; if(q.Count < (w ? 8 : 4)) return null;
                var a = q[1] & 3; var r = q[2] & 0x7F; tmcFrames++; var c = q.ToArray(); q.Clear();
                if(Crc(c, w ? 7 : 3) != c[w ? 7 : 3]) { tmcBad++; return null; }           // a real one stays silent too
                if(w)
                {
                    var v = (uint)(c[3] << 24 | c[4] << 16 | c[5] << 8 | c[6]); if(r == 1) regs[a, r] &= ~v; else regs[a, r] = v; regs[a, 2] = ++count[a];
                    if(r == 0x6C) ax[axes[a]].BothEdges = (v >> 29 & 1) != 0;      // CHOPCONF.dedge: a step on both edges
                    return null;
                }
                var g = regs[a, r]; var o = new byte[] { 5, 0xFF, (byte)r, (byte)(g >> 24), (byte)(g >> 16), (byte)(g >> 8), (byte)g, 0 }; o[7] = Crc(o, 7); return o;
            };
        }
        private static byte Crc(byte[] x, int n) { byte crc = 0; for(var i = 0; i < n; i++) { var c = x[i]; for(var j = 0; j < 8; j++) { crc = (byte)(((crc >> 7) ^ (c & 1)) != 0 ? (crc << 1) ^ 7 : crc << 1); c >>= 1; } } return crc; }
        private class SoftLine
        {
            public SoftLine(IMachine m, int baud, Func<byte, byte[]> chip, Action<bool> drive)
            {
                machine = m; this.chip = chip; this.drive = drive; drive(true);
                t = new Antmicro.Renode.Peripherals.Timers.LimitTimer(m.ClockSource, (ulong)baud * 16, null, "bit", limit: 16, direction: Direction.Ascending, workMode: WorkMode.OneShot, eventEnabled: true, autoUpdate: true);
                t.LimitReached += Tick;
            }
            public void Level(bool v) { level = v; if(busy || v) return; busy = true; bit = 0; if(machine.SystemBus.TryGetCurrentCPU(out var cpu)) cpu.SyncTime(); Wait(24); }        // start bit: look again in the middle of bit 0
            private void Wait(ulong n) { t.Enabled = false; t.Limit = n; t.Value = 0; t.Enabled = true; }
            private void Tick()
            {
                if(sending.Count > 0) { drive(sending.Dequeue()); Wait(16); return; }
                if(answering) { answering = busy = false; return; }
                if(bit < 8) { sh = sh >> 1 | (level ? 128 : 0); bit++; Wait(16); return; }
                busy = false; if(!level) return;                  // no stop bit: not a byte
                var o = chip((byte)sh); if(o == null) return;
                foreach(var b in o) { sending.Enqueue(false); for(var i = 0; i < 8; i++) sending.Enqueue((b >> i & 1) != 0); sending.Enqueue(true); }
                answering = busy = true; Wait(16 * 8);            // SENDDELAY: 8 bit times after the question
            }
            private readonly IMachine machine; private readonly Func<byte, byte[]> chip; private readonly Action<bool> drive; private readonly Antmicro.Renode.Peripherals.Timers.LimitTimer t;
            private readonly Queue<bool> sending = new Queue<bool>(); private bool level = true, busy, answering; private int bit, sh;
        }

        // ---- everything since the last question, on one line
        public string State()
        {
            var t = Now; var s = new StringBuilder(); var dt = Math.Max(1, t - last);
            s.AppendFormat(CultureInfo.InvariantCulture, "STATE {{\"t\":{0},\"ax\":[", machine.ElapsedVirtualTime.TimeElapsed.TotalSeconds);
            for(var i = 0; i < used; i++) { var a = ax[i]; s.Append(i > 0 ? "," : "").AppendFormat("[{0},{1},{2},{3},{4}]", a.Pos, a.En ? 1 : 0, a.Lost, a.Hit, a.HasStop && (a.Fault == "" ? Closed(a) : Connections[a.Out].IsSet == a.StopHigh) ? 1 : 0); a.Hit = 0; }
            s.Append("],\"duty\":[");
            for(var h = 0; h < 8; h++) { Heater(h, on[h]); s.Append(h > 0 ? "," : "").Append(((double)onTime[h] / dt).ToString("0.####", CultureInfo.InvariantCulture)); onTime[h] = 0; }
            s.AppendFormat("],\"tmc\":[{0},{1}],\"rx\":[", tmcFrames, tmcBad);
            lock(rx) for(var i = 0; i < 4; i++) { s.Append(i > 0 ? "," : "").Append('"').Append(rx[i]?.ToString() ?? "").Append('"'); rx[i]?.Clear(); }
            last = t; return s.Append("]}").ToString();
        }

        private readonly IMachine machine; private readonly SimAxis[] ax = new SimAxis[8]; private int used; private long tmcFrames, tmcBad; private readonly SoftLine[] line = new SoftLine[4];
        private readonly bool[] on = new bool[8]; private readonly ulong[] since = new ulong[8], onTime = new ulong[8]; private ulong last;
        private readonly IUART[] uart = new IUART[4]; private readonly StringBuilder[] rx = new StringBuilder[4];
    }

    // reset and clock control: every clock that is switched on is ready at once
    public class SimF1Rcc : IDoubleWordPeripheral, IKnownSize
    {
        public SimF1Rcc(IMachine m) { Reset(); }
        public long Size => 0x400;
        public void Reset() { Array.Clear(r, 0, r.Length); r[0] = 0x83; r[9] = 0x0C000000; }
        public uint ReadDoubleWord(long o)
        {
            var v = o / 4 < r.Length ? r[o / 4] : 0;
            if(o == 0) return (v & ~0x02020002u) | (v & 0x01010001u) << 1;
            if(o == 4) return (v & ~0xCu) | (v & 3) << 2;
            if(o == 0x20 || o == 0x24) return (v & ~2u) | (v & 1) << 1;
            return v;
        }
        public void WriteDoubleWord(long o, uint v) { if(o / 4 < r.Length) r[o / 4] = v; }
        private readonly uint[] r = new uint[16];
    }

    // flash controller: unlock, page erase, half-word programming (the program memory itself is Renode's 'flash')
    public class SimF1Flash : IDoubleWordPeripheral, IKnownSize
    {
        public SimF1Flash(IMachine m, int page = 2048) { machine = m; this.page = page; }
        public long Size => 0x400;
        public void Reset() { cr = 0x80; sr = 0; ar = 0; acr = 0x30; key = 0; }
        public uint ReadDoubleWord(long o) { switch(o) { case 0: return acr; case 0xC: return sr; case 0x10: return cr; case 0x14: return ar; case 0x1C: return 0x03FFFFFC; case 0x20: return 0xFFFFFFFF; } return 0; }
        public void WriteDoubleWord(long o, uint v)
        {
            switch(o)
            {
            case 0: acr = v | (v & 0x10) << 1; break;
            case 4: if(v == 0x45670123) key = 1; else if(v == 0xCDEF89AB && key == 1) { cr &= ~0x80u; key = 0; } break;
            case 0xC: sr &= ~(v & 0x34); break;
            case 0x14: ar = v; break;
            case 0x10:
                cr = v;
                if((v & 0x42) == 0x42) { var b = new byte[page]; for(var i = 0; i < page; i++) b[i] = 0xFF; machine.SystemBus.WriteBytes(b, (ulong)(ar & ~(uint)(page - 1))); cr &= ~0x40u; Erased++; }
                sr |= 0x20; break;
            }
        }
        public int Erased { get; private set; }
        private readonly IMachine machine; private readonly int page; private uint acr = 0x30, sr, cr = 0x80, ar; private int key;
    }

    // ADC: regular sequence, software start or continuous scan, one DMA request per conversion. 12 bits.
    public class SimF1Adc : IDoubleWordPeripheral, IWordPeripheral, IKnownSize
    {
        public SimF1Adc(IMachine m)
        {
            IRQ = new GPIO(); DMARequest = new GPIO();
            timer = new Antmicro.Renode.Peripherals.Timers.LimitTimer(m.ClockSource, 1000000, this, "conversion", limit: 20, eventEnabled: true, autoUpdate: true);
            timer.LimitReached += Convert_;
            for(var i = 0; i < 18; i++) value[i] = 4095;
            value[16] = 1750; value[17] = 1490;      // chip temperature, 1.2 V reference
        }
        public long Size => 0x400;
        public GPIO IRQ { get; }
        public GPIO DMARequest { get; }
        public void Set(int channel, int v) { value[channel] = (uint)Math.Max(0, Math.Min(4095, v)); }
        public void Reset() { Array.Clear(r, 0, r.Length); timer.Enabled = false; index = 0; }
        public ushort ReadWord(long o) => (ushort)ReadDoubleWord(o);
        public void WriteWord(long o, ushort v) => WriteDoubleWord(o, v);
        public uint ReadDoubleWord(long o)
        {
            if(o == 0x4C) { r[0] &= ~2u; Irq(); return r[0x4C / 4]; }
            return o / 4 < r.Length ? r[o / 4] : 0;
        }
        public void WriteDoubleWord(long o, uint v)
        {
            if(o / 4 >= r.Length) return;
            if(o == 0) { r[0] &= v; Irq(); return; }
            if(o == 8)
            {
                var was = r[2]; r[2] = v & ~0x0040000Cu & ~0x00600000u;                       // calibration done at once; start bits fall back
                var again = (v & 1) != 0 && (was & 1) != 0 && ((v ^ was) & ~1u & ~0x00700000u) == 0 && (v & 0x00500000) == 0;   // ADON written twice = start
                if((v & 1) == 0) { timer.Enabled = false; return; }
                if((v & 0x00400000) != 0 || again) { r[0] |= 0x10; index = 0; timer.Limit = (v & 0x102) == 0x102 ? 200u : 20u; timer.ResetValue();      // 20 us each; free-running with DMA 200 us (saves 50000 events a second, Marlin looks every ms)
                    timer.Enabled = true; }
                return;
            }
            r[o / 4] = v; Irq();
        }
        private void Convert_()
        {
            var len = (int)(r[0x2C / 4] >> 20 & 15) + 1; if((r[1] & 0x100) == 0) len = 1;     // no SCAN: only the first
            var reg = index < 6 ? 0x34 / 4 : index < 12 ? 0x30 / 4 : 0x2C / 4; var ch = (int)(r[reg] >> (index % 6) * 5 & 31);
            r[0x4C / 4] = ch < 18 ? value[ch] : 0;
            var dma = (r[2] & 0x100) != 0;
            if(++index >= len) { index = 0; r[0] |= 2; if((r[2] & 2) == 0) timer.Enabled = false; }
            if(dma) { DMARequest.Set(true); DMARequest.Set(false); }
            Irq();
        }
        private void Irq() => IRQ.Set((r[0] & 2) != 0 && (r[1] & 0x20) != 0);
        private readonly uint[] r = new uint[20], value = new uint[18]; private int index; private readonly Antmicro.Renode.Peripherals.Timers.LimitTimer timer;
    }

    // STM32F1 DMA: one unit per request, memory to memory at once. (Renode's G0 model moves the wrong number of bytes when memory is the source, and hides the enable bit.)
    public class SimF1Dma : IDoubleWordPeripheral, IKnownSize, IGPIOReceiver, INumberedGPIOOutput
    {
        public SimF1Dma(IMachine m) { bus = m.SystemBus; var d = new Dictionary<int, IGPIO>(); for(var i = 1; i < 8; i++) d[i] = new GPIO(); Connections = d; }
        public long Size => 0x400;
        public IReadOnlyDictionary<int, IGPIO> Connections { get; }      // 1-7, as in the manual
        public void Reset() { isr = 0; Array.Clear(c, 0, c.Length); }
        public uint ReadDoubleWord(long o) => o == 0 ? isr : o >= 8 && (o - 8) / 20 < 7 && (o - 8) % 20 < 16 ? c[(o - 8) / 20, (o - 8) % 20 / 4] : 0;
        public void WriteDoubleWord(long o, uint v)
        {
            if(o == 4) { for(var i = 0; i < 7; i++) { var f = v >> 4 * i & 15; if((f & 1) != 0) f = 15; isr &= ~(f << 4 * i); if((isr >> 4 * i & 14) == 0) isr &= ~(1u << 4 * i); Irq(i); } return; }
            if(o < 8 || (o - 8) / 20 >= 7 || (o - 8) % 20 >= 16) return;
            var n = (int)((o - 8) / 20); var k = (o - 8) % 20 / 4; var was = c[n, 0] & 1; c[n, k] = v;
            if(k == 0 && was == 0 && (v & 1) != 0) { count[n] = c[n, 1]; done[n] = 0; if((v & 0x4000) != 0) while(c[n, 1] > 0) Unit(n); }
            if(k == 0) Irq(n);
            if(k == 0 && was == 0 && (v & 0x4001) == 1) Started?.Invoke();
        }
        public event Action Started;
        public void OnGPIO(int request, bool v) { if(v && (c[request - 1, 0] & 1) != 0 && c[request - 1, 1] > 0) Unit(request - 1); }
        private void Unit(int n)
        {
            var r = c[n, 0]; var ps = 1 << (int)(r >> 8 & 3); var ms = 1 << (int)(r >> 10 & 3);
            ulong p = c[n, 2] + ((r & 0x40) != 0 ? done[n] * (uint)ps : 0), a = c[n, 3] + ((r & 0x80) != 0 ? done[n] * (uint)ms : 0);
            if((r & 0x10) != 0) Put(p, ps, Get(a, ms)); else Put(a, ms, Get(p, ps));
            done[n]++; c[n, 1]--; uint f = 0;
            if(done[n] == count[n] / 2) f |= 5;
            if(c[n, 1] == 0) { f |= 3; if((r & 0x20) != 0) { c[n, 1] = count[n]; done[n] = 0; } }
            if(f != 0) { isr |= f << 4 * n; Irq(n); }
        }
        private uint Get(ulong a, int s) => s == 1 ? bus.ReadByte(a) : s == 2 ? bus.ReadWord(a) : bus.ReadDoubleWord(a);
        private void Put(ulong a, int s, uint v) { if(s == 1) bus.WriteByte(a, (byte)v); else if(s == 2) bus.WriteWord(a, (ushort)v); else bus.WriteDoubleWord(a, v); }
        private void Irq(int n) => Connections[n + 1].Set((isr >> 4 * n & c[n, 0] & 14) != 0);
        private readonly IBusController bus; private uint isr; private readonly uint[,] c = new uint[7, 4]; private readonly uint[] count = new uint[7], done = new uint[7];
    }

    // STM32F1 SDIO host with an SDHC card in it (a file on this computer, opened by "Card"); without a card every question times out, as with an empty slot.
    public class SimF1Sdio : IDoubleWordPeripheral, IKnownSize
    {
        public SimF1Sdio(IMachine m) { IRQ = new GPIO(); DMARequest = new GPIO(); }
        public long Size => 0x400;
        public GPIO IRQ { get; }
        public GPIO DMARequest { get; }
        public void Card(string file) { card = new System.IO.FileStream(file, System.IO.FileMode.Open, System.IO.FileAccess.ReadWrite); state = 0; }
        public void Reset() { Array.Clear(r, 0, r.Length); sta = 0; fifo.Clear(); command = -1; }
        public uint ReadDoubleWord(long o)
        {
            if(o == 0x34) return sta | (fifo.Count > 0 && !writing ? 0x200000u | (fifo.Count >= 8 ? 0x8000u : 0) : 0x80000u) | (writing && fifo.Count < 32 ? 0x144000u : 0);
            if(o >= 0x80 && o < 0x100) { var v = fifo.Count > 0 ? fifo.Dequeue() : 0; if(!writing && fifo.Count == 0) Irq(); return v; }
            if(o == 0x48) return (uint)fifo.Count;
            return o / 4 < r.Length ? r[o / 4] : 0;
        }
        public void WriteDoubleWord(long o, uint v)
        {
            if(o == 0x38) { sta &= ~v; Irq(); return; }
            if(o >= 0x80 && o < 0x100) { fifo.Enqueue(v); Store(); return; }
            if(o / 4 >= r.Length) return; r[o / 4] = v;
            if(o == 0x3C) Irq();
            if(o == 0x0C && (v & 0x400) != 0) { Command((int)(v & 63), r[2], (v >> 6 & 1) != 0, (v >> 6 & 3) == 3); Data(); Irq(); }
            if(o == 0x2C) { if((v & 1) != 0) { fifo.Clear(); writing = (v & 2) == 0; r[0x30 / 4] = r[0x28 / 4]; } Data(); Irq(); }
        }
        private void Command(int n, uint arg, bool answer, bool longer)
        {
            var app = appNext; appNext = false; r[4] = (uint)n; var status = (uint)state << 9 | 0x100u;
            if(!answer) { if(n == 0) { state = 0; command = -1; } sta |= 0x80; return; }
            if(card == null) { sta |= 4; return; }
            uint a = status, b = 0, c = 0, d = 0; var blocks = (uint)(card.Length / 512);
            if(app && n == 41) { a = 0xC0FF8000; state = 1; }
            else if(app && n == 6) { }
            else if(app && n == 51) Give(new byte[] { 2, 0x35, 0x80, 0, 0, 0, 0, 0 });
            else if(app && n == 13) Give(new byte[64]);
            else if(app && (n == 42 || n == 23)) { }
            else switch(n)
            {
            case 55: appNext = true; a |= 0x20; break;
            case 8: if(state != 0) { sta |= 4; return; } a = arg & 0xFFF; break;
            case 2: a = 0x00534953; b = 0x494D4344; c = 0x10000000; d = 0x01000000; state = 2; break;
            case 3: a = 1u << 16 | status; state = 3; break;
            case 9: a = 0x400E0032; var size = blocks / 1024 - 1; b = 0x5B590000 | size >> 16; c = size << 16 | 0x7F80; d = 0x0A400000; break;
            case 7: state = arg >> 16 == 1 ? 4 : 3; break;
            case 6: Give(new byte[64]); break;
            case 13: case 16: break;
            case 12: command = -1; break;
            case 17: case 18: case 24: case 25: command = n; at = (long)arg * 512; break;
            default: sta |= 4; return;
            }
            r[5] = a; if(longer) { r[6] = b; r[7] = c; r[8] = d; } sta |= 0x40;
        }
        private void Give(byte[] x) { command = 100; give = x; }
        private void Data()       // starts when both the command and the data path are ready, whichever comes last
        {
            if((r[0x2C / 4] & 1) == 0 || command < 0) return;
            if(command == 24 || command == 25) { Store(); return; }
            if(writing) return;
            var n = (int)r[0x28 / 4]; var x = new byte[n + 3 & ~3]; if(command == 100) Array.Copy(give, x, Math.Min(n, give.Length)); else { card.Seek(at, System.IO.SeekOrigin.Begin); card.Read(x, 0, n); Reads += n / 512; }
            for(var i = 0; i < x.Length; i += 4) fifo.Enqueue(BitConverter.ToUInt32(x, i));
            End(); if((r[0x2C / 4] & 8) != 0) for(var i = 0; i < x.Length / 4; i++) { DMARequest.Set(true); DMARequest.Set(false); }
        }
        private void Store()
        {
            if(!writing || (r[0x2C / 4] & 1) == 0 || command != 24 && command != 25) return;
            var words = (int)r[0x28 / 4] / 4; if((r[0x2C / 4] & 8) != 0 && !asking) { asking = true; for(var i = fifo.Count; i < words; i++) { DMARequest.Set(true); DMARequest.Set(false); } asking = false; }
            if(asking || fifo.Count < words) return;
            card.Seek(at, System.IO.SeekOrigin.Begin); for(var i = 0; i < words; i++) card.Write(BitConverter.GetBytes(fifo.Dequeue()), 0, 4); card.Flush(); Writes += words / 128; End(); Irq();
        }
        private void End() { command = -1; r[0x2C / 4] &= ~1u; r[0x30 / 4] = 0; sta |= 0x500; }
        private void Irq() => IRQ.Set((ReadDoubleWord(0x34) & r[0x3C / 4]) != 0);
        public int Reads { get; private set; }
        public int Writes { get; private set; }
        private System.IO.FileStream card; private readonly uint[] r = new uint[20]; private readonly Queue<uint> fifo = new Queue<uint>(); private uint sta; private int state, command = -1; private long at; private bool appNext, writing, asking; private byte[] give;
    }

    // STM32F1 SPI port as master with an SDHC card on it in SPI mode (a file on this computer, opened by "Card"); without a card the line stays high, as with an empty slot.
    // Physical Layer Simplified Specification 7: commands, R1/R3/R7 answers, data tokens, CRC7 and CRC16. A byte takes no time. Input 0 = the card's select pin.
    public class SimF1SpiCard : IDoubleWordPeripheral, IWordPeripheral, IBytePeripheral, IKnownSize, IGPIOReceiver
    {
        public SimF1SpiCard(IMachine m, SimF1Dma dma) { IRQ = new GPIO(); RxRequest = new GPIO(); TxRequest = new GPIO(); dma.Started += Pump; }
        public long Size => 0x400;
        public GPIO IRQ { get; }
        public GPIO RxRequest { get; }
        public GPIO TxRequest { get; }
        public void Card(string file) { card = new System.IO.FileStream(file, System.IO.FileMode.Open, System.IO.FileAccess.ReadWrite); }
        public void Reset() { cr1 = cr2 = dr = 0; full = false; Deselect(); }
        public void OnGPIO(int n, bool v) { selected = !v; if(v) Deselect(); }
        public byte ReadByte(long o) => (byte)ReadDoubleWord(o);
        public void WriteByte(long o, byte v) => WriteDoubleWord(o, v);
        public ushort ReadWord(long o) => (ushort)ReadDoubleWord(o);
        public void WriteWord(long o, ushort v) => WriteDoubleWord(o, v);
        public uint ReadDoubleWord(long o)
        {
            switch(o) { case 0: return cr1; case 4: return cr2; case 8: return 2u | (full ? 1u : 0); case 0xC: full = false; Irq(); return dr; default: return 0; }
        }
        public void WriteDoubleWord(long o, uint v)
        {
            if(o == 0) cr1 = v;
            if(o == 4) { cr2 = v; Irq(); Pump(); }
            if(o != 0xC || (cr1 & 0x40) == 0) return;
            sent = true; dr = (cr1 & 0x800) != 0 ? (uint)(Byte((byte)(v >> 8)) << 8 | Byte((byte)v)) : Byte((byte)v); full = true; Irq();
            if((cr2 & 1) != 0) { RxRequest.Set(true); RxRequest.Set(false); }
        }
        private void Pump() { if(pumping) return; pumping = true; do { sent = false; if((cr2 & 2) != 0) { TxRequest.Set(true); TxRequest.Set(false); } } while(sent); pumping = false; }
        private void Irq() => IRQ.Set((cr2 & 0x80) != 0 || (cr2 & 0x40) != 0 && full);
        private void Deselect() { answer.Clear(); got.Clear(); reading = writing = many = false; data = null; }
        // one byte each way
        private byte Byte(byte b)
        {
            if(card == null || !selected) return 0xFF;
            var back = (byte)0xFF; if(answer.Count == 0 && reading && got.Count == 0 && b == 0xFF) Block();
            if(answer.Count > 0) back = answer.Dequeue();
            if(data != null) { data[have++] = b; if(have == 514) Store(); return back; }
            if(writing && got.Count == 0 && answer.Count == 0) { if(b == 0xFE || b == 0xFC) { data = new byte[514]; have = 0; return back; } if(b == 0xFD) { writing = false; return back; } }
            if(got.Count == 0 && (b & 0xC0) != 0x40) return back;
            got.Add(b); if(got.Count == 6) { var c = got.ToArray(); got.Clear(); Command(c); }
            return back;
        }
        private void Command(byte[] c)
        {
            var n = c[0] & 63; var arg = (long)c[1] << 24 | (long)c[2] << 16 | (long)c[3] << 8 | c[4]; var app = appNext; appNext = false; answer.Clear();
            if(n == 12) { reading = false; Say(0xFF); } Say(0xFF);                          // one byte of waiting; after "stop" one more that means nothing
            if((crcOn || n == 0 || n == 8) && c[5] != Crc7(c, 5)) { Say((byte)(idle ? 9 : 8)); return; }
            var ok = (byte)(idle ? 1 : 0);
            if(app && n == 41) { idle = false; Say(0); }
            else if(app && n == 13) { Say(0, 0); Token(new byte[64]); }
            else if(app && (n == 23 || n == 42)) Say(ok);
            else switch(n)
            {
            case 0: idle = true; crcOn = false; reading = writing = false; Say(1); break;
            case 8: Say(ok, 0, 0, c[3], c[4]); break;
            case 55: appNext = true; Say(ok); break;
            case 58: Say(ok, (byte)(idle ? 0x40 : 0xC0), 0xFF, 0x80, 0); break;
            case 59: crcOn = (arg & 1) != 0; Say(ok); break;
            case 12: case 16: case 32: case 33: case 38: Say(ok); break;
            case 13: Say(ok, 0); break;
            case 9: { var s = card.Length / 512 / 1024 - 1; var x = new byte[] { 0x40, 0x0E, 0, 0x32, 0x5B, 0x59, (byte)(s >> 16), (byte)(s >> 8), (byte)s, 0x7F, 0x80, 0x0A, 0x40, 0, 0, 0 }; x[15] = Crc7(x, 15); Say(ok); Token(x); break; }
            case 10: { var x = new byte[] { 1, 0x53, 0x49, 0x53, 0x49, 0x4D, 0x43, 0x44, 0x10, 0, 0, 0, 1, 1, 0xAC, 0 }; x[15] = Crc7(x, 15); Say(ok); Token(x); break; }
            case 17: case 18: if((arg + 1) * 512 > card.Length) { Say(0x40); break; } at = arg * 512; many = n == 18; reading = true; Say(0); Block(); break;
            case 24: case 25: if((arg + 1) * 512 > card.Length) { Say(0x40); break; } at = arg * 512; many = n == 25; writing = true; Say(0); break;
            default: Say((byte)(ok | 4)); break;
            }
        }
        private void Block() { var x = new byte[512]; card.Seek(at, System.IO.SeekOrigin.Begin); card.Read(x, 0, 512); at += 512; Reads++; Token(x); if(!many) reading = false; }
        private void Store()
        {
            var x = data; data = null; if(crcOn && Crc16(x, 512) != (x[512] << 8 | x[513])) { Say(0x0B); return; }
            card.Seek(at, System.IO.SeekOrigin.Begin); card.Write(x, 0, 512); card.Flush(); at += 512; Writes++; Say(0x05, 0, 0); if(!many) writing = false;
        }
        private void Token(byte[] x) { Say(0xFF, 0xFE); foreach(var b in x) answer.Enqueue(b); var c = Crc16(x, x.Length); Say((byte)(c >> 8), (byte)c); }
        private void Say(params byte[] x) { foreach(var b in x) answer.Enqueue(b); }
        private static byte Crc7(byte[] x, int n) { var c = 0; for(var i = 0; i < n; i++) for(var k = 7; k >= 0; k--) { var t = (c >> 6 ^ x[i] >> k) & 1; c = c << 1 & 0x7F; if(t != 0) c ^= 9; } return (byte)(c << 1 | 1); }
        private static int Crc16(byte[] x, int n) { var c = 0; for(var i = 0; i < n; i++) { c ^= x[i] << 8; for(var k = 0; k < 8; k++) c = (c & 0x8000) != 0 ? (c << 1 ^ 0x1021) & 0xFFFF : c << 1; } return c; }
        public int Reads { get; private set; }
        public int Writes { get; private set; }
        private uint cr1, cr2, dr; private bool full, sent, pumping, selected, idle = true, crcOn, appNext, reading, writing, many; private long at; private int have; private byte[] data;
        private System.IO.FileStream card; private readonly Queue<byte> answer = new Queue<byte>(); private readonly List<byte> got = new List<byte>();
    }

    // STM32F1 timer: counter, prescaler, auto-reload, four compare channels, their interrupts and PWM outputs. (Renode's own loses the compare
    // interrupt that Marlin's temperature timer lives on, and does not know that a compare value above the reload value matches at the overflow, RM0008 TIMx_SR.CC1IF.)
    // Not modelled: input capture, centre-aligned and down counting, one-pulse, slave modes, the complementary outputs, DMA requests.
    public class SimF1Timer : IDoubleWordPeripheral, IWordPeripheral, IKnownSize, INumberedGPIOOutput
    {
        public SimF1Timer(IMachine m, ulong frequency)
        {
            machine = m; IRQ = new GPIO(); var d = new Dictionary<int, IGPIO>(); for(var i = 0; i < 4; i++) d[i] = new GPIO(); Connections = d;
            t = new Antmicro.Renode.Peripherals.Timers.LimitTimer(m.ClockSource, frequency, this, "count", limit: 0x10000, direction: Direction.Ascending, workMode: WorkMode.OneShot, eventEnabled: true, autoUpdate: true);
            t.LimitReached += () => { cnt += delta; delta = 0; Event(); Plan(); };
            Reset();
        }
        public long Size => 0x400;
        public GPIO IRQ { get; }
        public IReadOnlyDictionary<int, IGPIO> Connections { get; }
        public void Reset() { t.Enabled = false; Array.Clear(r, 0, r.Length); r[ARR] = arr = 0xFFFF; psc = 0; cnt = 0; delta = 0; Array.Clear(ccr, 0, 4); Out(); Irq(); }
        public ushort ReadWord(long o) => (ushort)ReadDoubleWord(o);
        public void WriteWord(long o, ushort v) => WriteDoubleWord(o, v);
        public uint ReadDoubleWord(long o)
        {
            var i = o / 4; if(i >= r.Length) return 0;
            if(i == CNT) { Sync(); Plan(); return cnt; }
            return r[i];
        }
        public void WriteDoubleWord(long o, uint v)
        {
            var i = o / 4; v &= 0xFFFF; if(i >= r.Length) return;
            if(i == SR) { r[SR] &= v; Irq(); return; }
            if(i == DIER) { r[DIER] = v; Irq(); return; }
            Sync();
            if(i == CNT) cnt = v;
            else if(i == EGR) { if((v & 1) != 0) { Update((r[0] & 4) == 0); cnt = 0; Match(); } for(var c = 0; c < 4; c++) if((v >> c + 1 & 1) != 0) r[SR] |= 2u << c; Irq(); }
            else
            {
                r[i] = v;
                if(i == ARR && (r[0] & 0x80) == 0) arr = v;
                if(i >= 13 && i < 17 && (Ccm((int)i - 13) & 8) == 0) { ccr[i - 13] = v; if((r[0] & 1) != 0 && v == cnt) Match(); }
            }
            Out(); Plan();
        }
        private int Ccm(int c) => (int)(r[6 + c / 2] >> c % 2 * 8 & 255);
        private void Sync() { if(!t.Enabled) return; if(machine.SystemBus.TryGetCurrentCPU(out var cpu)) cpu.SyncTime(); if(delta == 0) return; var e = (uint)t.Value; if(e >= delta) e = delta - 1; cnt += e; delta = 0; }
        private void Update(bool flag)
        {
            arr = r[ARR]; psc = r[PSC]; for(var c = 0; c < 4; c++) ccr[c] = r[13 + c];
            if(flag && (r[0] & 2) == 0) r[SR] |= 1;
        }
        private void Event()
        {
            if(cnt == arr + 1) { for(var c = 0; c < 4; c++) if(ccr[c] > arr) r[SR] |= 2u << c; Update(true); cnt = 0; }
            else if(cnt > 0xFFFF) cnt = 0;
            Match(); Out(); Irq();
        }
        private void Match()
        {
            for(var c = 0; c < 4; c++)
            {
                if(ccr[c] != cnt) continue;
                r[SR] |= 2u << c; var mode = Ccm(c) >> 4 & 7;
                if(mode == 1) reference[c] = true; else if(mode == 2) reference[c] = false; else if(mode == 3) reference[c] = !reference[c];
            }
            Irq();
        }
        private void Plan()       // sleep until the next moment at which something can be seen from outside
        {
            t.Enabled = false; delta = 0; if((r[0] & 1) == 0 || arr == 0) return;
            uint next = cnt <= arr ? arr + 1 : 0x10000;
            for(var c = 0; c < 4; c++) if(((r[DIER] >> c + 1 & 1) != 0 || (r[CCER] >> 4 * c & 1) != 0 || (r[SR] >> c + 1 & 1) == 0) && ccr[c] > cnt && ccr[c] < next) next = ccr[c];
            delta = next - cnt; t.Divider = psc + 1; t.Limit = delta; t.Value = 0; t.Enabled = true;
        }
        private void Out()
        {
            for(var c = 0; c < 4; c++)
            {
                var mode = Ccm(c) >> 4 & 7; if(mode == 4) reference[c] = false; else if(mode == 5) reference[c] = true; else if(mode == 6) reference[c] = cnt < ccr[c]; else if(mode == 7) reference[c] = cnt >= ccr[c];
                var v = (r[CCER] >> 4 * c & 1) != 0 && reference[c] != ((r[CCER] >> 4 * c & 2) != 0); if(Connections[c].IsSet != v) Connections[c].Set(v);
            }
        }
        private void Irq() => IRQ.Set((r[SR] & r[DIER] & 0x5F) != 0);
        private const int DIER = 3, SR = 4, EGR = 5, CCER = 8, CNT = 9, PSC = 10, ARR = 11;
        private readonly uint[] r = new uint[20], ccr = new uint[4]; private readonly bool[] reference = new bool[4]; private uint cnt, delta, arr, psc;
        private readonly IMachine machine; private readonly Antmicro.Renode.Peripherals.Timers.LimitTimer t;
    }

    // AFIO: which port's pin n reaches interrupt line n (end switches wake Marlin this way). The pin remap bits are kept but not acted on.
    public class SimF1Afio : IDoubleWordPeripheral, IKnownSize, INumberedGPIOOutput
    {
        public SimF1Afio(IMachine m, SimF1Port[] ports)
        {
            port = ports; var d = new Dictionary<int, IGPIO>(); for(var i = 0; i < 16; i++) d[i] = new GPIO(); Connections = d;
            for(var i = 0; i < port.Length; i++) { var j = i; port[i].LineChanged += (pin, v) => { if(Of(pin) == j) Connections[pin].Set(v); }; }
        }
        public long Size => 0x400;
        public IReadOnlyDictionary<int, IGPIO> Connections { get; }
        public void Reset() { Array.Clear(r, 0, r.Length); }
        public uint ReadDoubleWord(long o) => o / 4 < r.Length ? r[o / 4] : 0;
        public void WriteDoubleWord(long o, uint v)
        {
            if(o / 4 >= r.Length) return; r[o / 4] = v;
            if(o >= 8 && o < 0x18) for(var p = 0; p < 4; p++) { var pin = (int)(o - 8) + p; if(Of(pin) < port.Length) Connections[pin].Set(port[Of(pin)].Line(pin)); }
        }
        private int Of(int pin) => (int)(r[2 + pin / 4] >> pin % 4 * 4 & 15);
        private readonly uint[] r = new uint[8]; private readonly SimF1Port[] port;
    }

    // GPIO port with the line levels of real pins. (Renode's own F1 port forgets writes to a pin that is still an input and has no pull-ups or open drain.)
    // Output "pin": what the chip puts on the line. Input "pin": what the board puts on it.
    public class SimF1Port : IDoubleWordPeripheral, IWordPeripheral, IKnownSize, INumberedGPIOOutput, IGPIOReceiver, ILocalGPIOReceiver
    {
        public SimF1Port(IMachine m) { var d = new Dictionary<int, IGPIO>(); for(var i = 0; i < 16; i++) { d[i] = pin[i] = new GPIO(); af[i] = new Af(this, i); } Connections = d; Reset(); }
        public long Size => 0x400;
        public IReadOnlyDictionary<int, IGPIO> Connections { get; }
        public event Action<int, bool> LineChanged;
        public bool Line(int n) => (Idr() >> n & 1) != 0;
        public void FloatHigh(int n) { floatHigh |= 1u << n; Update(); }       // the board has a pull-up there
        public void Reset() { cr = 0x4444444444444444; odr = 0; Masks(); }
        public void OnGPIO(int n, bool v) { ext = v ? ext | 1u << n : ext & ~(1u << n); driven |= 1u << n; LineChanged?.Invoke(n, Line(n)); }
        public IGPIOReceiver GetLocalReceiver(int n) => af[n];
        public ushort ReadWord(long o) => (ushort)(ReadDoubleWord(o & ~3) >> (int)(o & 2) * 8);
        public void WriteWord(long o, ushort v) { WriteDoubleWord(o, v); }
        public uint ReadDoubleWord(long o) => o == 8 ? Idr() : o == 0xC ? odr : o == 0 ? (uint)cr : o == 4 ? (uint)(cr >> 32) : 0;
        private uint Idr() { var e = ext | ~driven; return (input & (driven & ext | ~driven & level) | drain & level & e | ~input & ~drain & level) & 0xFFFF; }
        public void WriteDoubleWord(long o, uint v)
        {
            switch(o)
            {
            case 0: cr = cr & 0xFFFFFFFF00000000 | v; Masks(); return; case 4: cr = cr & 0xFFFFFFFF | (ulong)v << 32; Masks(); return;
            case 0xC: odr = v & 0xFFFF; break; case 0x10: odr = odr & ~(v >> 16) | v & 0xFFFF; break; case 0x14: odr &= ~v; break;
            default: return;
            }
            Update();
        }
        private void Masks()      // CRL/CRH, per pin: bits 0-1 MODE (0 = input), 2-3 CNF
        {
            input = pull = drain = alt = 0;
            for(var i = 0; i < 16; i++) { var c = (uint)(cr >> 4 * i & 15); var b = 1u << i; if((c & 3) == 0) { input |= b; if(c == 8) pull |= b; } else { if((c & 4) != 0) drain |= b; if((c & 8) != 0) alt |= b; } }
            Update();
        }
        private void Update()
        {
            var now = input & (pull & odr | ~pull & floatHigh) | alt & afLevel | ~input & ~alt & odr; now &= 0xFFFF; var diff = now ^ level; level = now;
            for(var i = 0; diff != 0; i++, diff >>= 1) if((diff & 1) != 0) pin[i].Set((now >> i & 1) != 0);
        }
        private class Af : IGPIOReceiver
        {
            public Af(SimF1Port p, int n) { port = p; bit = 1u << n; }
            public void Reset() { }
            public void OnGPIO(int timer, bool v) { port.afLevel = v ? port.afLevel | bit : port.afLevel & ~bit; if((port.alt & bit) != 0) port.Update(); }
            private readonly SimF1Port port; private readonly uint bit;
        }
        private ulong cr; private uint odr, ext, driven, floatHigh, level, afLevel, input, pull, drain, alt; private readonly GPIO[] pin = new GPIO[16]; private readonly Af[] af = new Af[16];
    }
}
