import ctypes, signal, struct, subprocess, zlib
_libc = ctypes.CDLL(None)
def die_with_us():
    """for Popen(preexec_fn=...): the kernel ends the emulator when the simulator ends, however that happens (1 = PR_SET_PDEATHSIG)"""
    _libc.prctl(1, signal.SIGKILL)
def ppm_to_png(ppm, png):
    d = open(ppm, "rb").read(); p = d.split(None, 4); w, h = int(p[1]), int(p[2]); return rgb_png(d[-w*h*3:], w, h, png)
def rgb_png(px, w, h, png):
    raw = b"".join(b"\0" + px[y*w*3:(y+1)*w*3] for y in range(h))
    c = lambda t, b: struct.pack(">I", len(b)) + t + b + struct.pack(">I", zlib.crc32(t + b))
    open(png, "wb").write(b"\x89PNG\r\n\x1a\n" + c(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)) + c(b"IDAT", zlib.compress(raw, 6)) + c(b"IEND", b"")); return png
def fat_card(img, files):
    """a 2 GB FAT32 card or stick with [(path, name)] on it; needs the ordinary programs mkfs.fat and mcopy (dosfstools, mtools)"""
    open(img, "wb").truncate(2 << 30)
    subprocess.run(["mkfs.fat", "-F32", "-s", "32", img], check=True, stdout=subprocess.DEVNULL)
    for f, n in files: subprocess.run(["mcopy", "-i", img, f, "::/" + n], check=True)
