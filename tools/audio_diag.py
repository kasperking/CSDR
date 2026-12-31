"""Audio / USB ring measurements on the running radio (ST-Link + USB sound card).

Reads and zeroes g_audio_diag, rx_overrun_count and g_usb_audio over SWD in
HOTPLUG mode, so the radio is neither reset nor halted.  Windows only.

  python tools/audio_diag.py read
  python tools/audio_diag.py rx 60            capture for 60 s, then report
  python tools/audio_diag.py rx 30 --key MENU --times 10
  python tools/audio_diag.py stack            lowest free stack since boot
  python tools/audio_diag.py crash            what ended the previous run
"""
import argparse
import ctypes
import os
import re
import subprocess
import threading
import time
from ctypes import wintypes as w

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ELF = os.path.join(ROOT, "Debug", "CSDR.elf")
IDE = r"C:\ST\STM32CubeIDE_2.1.1\STM32CubeIDE\plugins"
NM = os.path.join(IDE, "com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32."
                  "14.3.rel1.win32_1.0.100.202602081740", "tools", "bin", "arm-none-eabi-nm.exe")
CLI = r"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"
MHZ = 480.0

DIAG = ["blocks", "start_max", "end_max", "late_start", "late_end", "both_pending",
        "isr_gap_max", "isr_gap_long", "rx_ring_low", "tx_ring_low"] + \
       ["h%d" % i for i in range(8)] + ["tx_due_us"]
KEYS = dict(MODE=0, BAND=1, MENU=2, TUNE=8, F4=9, F3=10, F2=11, F1=12)

_sym = {}


def sym(name):
    if not _sym:
        for ln in subprocess.check_output([NM, ELF], text=True).splitlines():
            p = ln.split()
            if len(p) == 3:
                _sym[p[2]] = int(p[0], 16)
    return _sym[name]


def cli(*args):
    r = subprocess.run([CLI, "-c", "port=SWD", "mode=HOTPLUG", *args],
                       capture_output=True, text=True, errors="replace")
    if "Error" in r.stdout:
        raise RuntimeError(r.stdout[-600:])
    return r.stdout


def parse(out):
    mem = {}
    for ln in out.splitlines():
        m = re.match(r"\s*0x([0-9A-Fa-f]{8})\s*:\s*((?:[0-9A-Fa-f]{8}\s*)+)$", ln)
        if m:
            a = int(m.group(1), 16)
            for i, v in enumerate(m.group(2).split()):
                mem[a + 4 * i] = int(v, 16)
    return mem


def r32(addr, words=1):
    mem = parse(cli("-r32", hex(addr), str(words * 4)))
    return [mem[addr + 4 * i] for i in range(words)]


def w32(addr, *vals):
    cli("-w32", hex(addr), *[hex(v) for v in vals])


def usb_counters():
    """Counter block of g_usb_audio: located by the offsets in the ELF's struct."""
    return sym("g_usb_audio") + USB_OFF


USB_OFF = None          # filled by offsets()
USB_NAMES = ["rx_overrun", "rx_overrun_write", "rx_underrun", "tx_overrun",
             "tx_underrun", "dropped", "usb_rx_frames", "usb_tx_frames"]


def offsets():
    global USB_OFF
    gdb = NM.replace("-nm.exe", "-gdb.exe")
    out = subprocess.check_output(
        [gdb, "-batch", "-ex", "p/d (int)&((USB_Audio_Handle_t*)0)->rx_overrun", ELF],
        text=True, stderr=subprocess.DEVNULL)
    USB_OFF = int(out.split("=")[1])


def zero():
    """The counters keep running, so the CLI's read-back check always fails; the
    write itself is confirmed by the block count starting again from near 0."""
    try:
        w32(sym("g_audio_diag"), *([0] * len(DIAG)))
    except RuntimeError:
        pass
    if r32(sym("g_audio_diag"))[0] > 2000:
        raise RuntimeError("g_audio_diag was not zeroed")


def snapshot():
    a, o, u = sym("g_audio_diag"), sym("rx_overrun_count"), usb_counters()
    mem = parse(cli("-r32", hex(a), str(4 * len(DIAG)), "-r32", hex(o), "4",
                    "-r32", hex(u), str(4 * len(USB_NAMES))))
    d = {k: mem[a + 4 * i] for i, k in enumerate(DIAG)}
    d["sai_lost"] = mem[o]
    d.update({k: mem[u + 4 * i] for i, k in enumerate(USB_NAMES)})
    return d


def report(d, base=None, title=""):
    b = base or {}
    dif = lambda k: d[k] - b.get(k, 0)
    low = lambda v: "-" if v == 0 else "%d B (%.1f ms)" % (v - 1, (v - 1) / 192.0)
    print("== %s" % title)
    print("  start delay max %.2f ms  end max %.2f ms  late %d  both %d  of %d blocks" % (
        d["start_max"] / MHZ / 1e3, d["end_max"] / MHZ / 1e3, d["late_start"],
        d["both_pending"], d["blocks"]))
    print("  hist 0..7+ ms: " + " ".join(str(d["h%d" % i]) for i in range(8)))
    print("  SAI gap max %.2f ms  stops %d  lost blocks %d  TX due %d us" % (
        d["isr_gap_max"] / MHZ / 1e3, d["isr_gap_long"], dif("sai_lost"), d["tx_due_us"]))
    print("  RX ring low %s  TX ring low %s" % (low(d["rx_ring_low"]), low(d["tx_ring_low"])))
    print("  rx_underrun %d  rx_overrun %d  tx_underrun %d  tx_overrun %d" % tuple(
        dif(k) for k in ("rx_underrun", "rx_overrun", "tx_underrun", "tx_overrun")), flush=True)


def stack():
    """RuntimeDiag_Init fills the unused stack; the first word changed above the
    heap marks the deepest use."""
    lo, hi = (sym("_ebss") + 3) & ~3, sym("_estack")
    mem = parse(cli("-r32", hex(lo), hex(hi - lo)))
    a = lo
    while a < hi and mem.get(a) != 0xDEADC0DE:      # .bss end and heap
        a += 4
    start = a
    while a < hi and mem.get(a) == 0xDEADC0DE:
        a += 4
    print("stack+heap %d B  heap %d B  deepest stack %d B  never used %d B" % (
        hi - lo, start - lo, hi - a, a - start))


def crash():
    v = r32(sym("g_crash"), 7)
    name = ["none", "WATCHDOG", "CPU FAULT", "NMI", "ERROR_HANDLER"]
    print("last run ended by: %s  pc %08X  lr %08X  CFSR %08X  HFSR %08X" % (
        name[v[0]] if v[0] < 5 else v[0], *v[1:5]))
    print("RCC_RSR %08X  power hold back after %d ms" % (v[5], v[6]))


def press(name, hold=0.0):
    """Fake a PCA9555 key: 0 = pressed.  The CLI call itself takes ~0.5 s or more."""
    a = sym("g_pca9555_raw")
    cli("-w16", hex(a), hex(0xFFFF & ~(1 << KEYS[name])))
    if hold:
        time.sleep(hold)
    cli("-w16", hex(a), "0xFFFF")


# ── Windows capture / playback, 48 kHz 16-bit stereo ────────────────────────
class WFX(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("tag", w.WORD), ("ch", w.WORD), ("rate", w.DWORD), ("bps", w.DWORD),
                ("align", w.WORD), ("bits", w.WORD), ("cb", w.WORD)]


class HDR(ctypes.Structure):
    _fields_ = [("data", ctypes.c_void_p), ("len", w.DWORD), ("rec", w.DWORD),
                ("user", ctypes.c_void_p), ("flags", w.DWORD), ("loops", w.DWORD),
                ("next", ctypes.c_void_p), ("res", ctypes.c_void_p)]


class CAPS(ctypes.Structure):
    _fields_ = [("mid", w.WORD), ("pid", w.WORD), ("ver", w.UINT), ("name", w.WCHAR * 32),
                ("fmt", w.DWORD), ("ch", w.WORD), ("r", w.WORD), ("sup", w.DWORD)]


mm = ctypes.WinDLL("winmm")


def find_dev(kind):
    for i in range(getattr(mm, "wave%sGetNumDevs" % kind)()):
        c = CAPS()
        getattr(mm, "wave%sGetDevCapsW" % kind)(ctypes.c_size_t(i), ctypes.byref(c), ctypes.sizeof(c))
        if "CSDR" in c.name:
            return i
    raise RuntimeError("no CSDR %s device" % kind)


class Stream:
    """Keeps one direction open; captured data is thrown away, playback is a tone or silence."""

    def __init__(self, kind, tone_hz=0.0, level=0.0):
        import numpy as np
        self.kind, self.h = kind, ctypes.c_void_p()
        fx = WFX(1, 2, 48000, 192000, 4, 16, 0)
        rc = getattr(mm, "wave%sOpen" % kind)(ctypes.byref(self.h), find_dev(kind),
                                              ctypes.byref(fx), None, None, 0)
        if rc:
            raise RuntimeError("wave%sOpen -> %d" % (kind, rc))
        self.n, self.ph, self.tone, self.lev, self.np = 4800, 0, tone_hz, level, np
        self.bufs, self.stop = [], False
        for _ in range(8):
            mem = ctypes.create_string_buffer(self.n * 4)
            hd = HDR(ctypes.cast(mem, ctypes.c_void_p), self.n * 4)
            getattr(mm, "wave%sPrepareHeader" % kind)(self.h, ctypes.byref(hd), ctypes.sizeof(hd))
            self.bufs.append((hd, mem))
            self._queue(hd, mem)
        if kind == "In":
            mm.waveInStart(self.h)
        self.t = threading.Thread(target=self._run, daemon=True)
        self.t.start()

    def _queue(self, hd, mem):
        if self.kind == "Out":
            np = self.np
            t = (np.arange(self.n) + self.ph) / 48000.0
            self.ph += self.n
            s = (32767 * self.lev * np.sin(2 * np.pi * self.tone * t)).astype("<i2")
            ctypes.memmove(mem, np.repeat(s, 2).tobytes(), self.n * 4)
            mm.waveOutWrite(self.h, ctypes.byref(hd), ctypes.sizeof(hd))
        else:
            mm.waveInAddBuffer(self.h, ctypes.byref(hd), ctypes.sizeof(hd))

    def _run(self):
        while not self.stop:
            for hd, mem in self.bufs:
                if hd.flags & 1:            # WHDR_DONE
                    hd.flags &= ~1
                    self._queue(hd, mem)
            time.sleep(0.01)

    def close(self):
        self.stop = True
        self.t.join()
        getattr(mm, "wave%sReset" % self.kind)(self.h)
        for hd, _ in self.bufs:
            getattr(mm, "wave%sUnprepareHeader" % self.kind)(self.h, ctypes.byref(hd), ctypes.sizeof(hd))
        getattr(mm, "wave%sClose" % self.kind)(self.h)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["read", "rx", "stack", "crash"])
    ap.add_argument("secs", nargs="?", type=float, default=30)
    ap.add_argument("--key", choices=list(KEYS))
    ap.add_argument("--times", type=int, default=10)
    a = ap.parse_args()
    if a.cmd in ("stack", "crash"):
        return globals()[a.cmd]()
    offsets()
    if a.cmd == "read":
        report(snapshot(), title="now")
        return
    s = Stream("In")
    try:
        time.sleep(1.0)
        zero()
        b = snapshot()
        t0 = time.time()
        if a.key:
            for _ in range(a.times):
                press(a.key)
                time.sleep(0.3)
        time.sleep(max(0.0, a.secs - (time.time() - t0)))
        report(snapshot(), b, "RX %.0f s %s" % (time.time() - t0, a.key or "idle"))
    finally:
        s.close()


if __name__ == "__main__":
    main()
