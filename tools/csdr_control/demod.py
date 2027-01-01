"""Receiver for the I/Q stream, so it can be heard on the PC.

Levels, AGC times, squelch and FM scale follow sdr_dsp.c in the firmware, so I/Q
sounds like Demod.  The radio's NR, NB, notch, beat cancel and tone controls
are not in the I/Q stream and are not done here.
"""
import threading
import time
from collections import deque

import numpy as np

from stream import RATE

BLOCK = 960                     # 20 ms, the capture's block
MS = RATE // 1000
CH_TAPS, AF_TAPS = 2049, 1025
CH_FFT, AF_FFT = 3072, 2048     # >= taps - 1 + BLOCK
AHEAD = 2 * MS                  # the AGC sees a peak before it is heard
LSB, USB, CW, FM, AM, DIGU, DIGL = 1, 2, 3, 4, 5, 6, 9
FM_DEV = 6000.0                 # deviation that gives full scale
AGC = {CW: (0.25, 0.05), AM: (1.2, 0.4)}        # decay, hang in s
AGC_SSB = (0.5, 0.15)
AGC_TARGET, AGC_MAX, AGC_MIN = 0.21, 64.0, 0.01


def channel(a, b):
    """Frequency response of a filter that passes a..b Hz (either may be negative)."""
    n = np.arange(CH_TAPS) - CH_TAPS // 2
    w = b - a
    h = w / RATE * np.sinc(w / RATE * n) * np.hamming(CH_TAPS)
    return np.fft.fft(h * np.exp(1j * np.pi * (a + b) / RATE * n), CH_FFT).astype(np.complex64)


def audio(mode):
    """Low-pass, no DC, and de-emphasis in FM."""
    f = np.fft.rfftfreq(AF_FFT, 1 / RATE)
    top = 1500.0 if mode == CW else 4000.0
    g = np.clip((top * 1.15 - f) / (top * 0.3), 0, 1)
    g = g * g * (3 - 2 * g) * f / np.sqrt(f * f + 40.0 ** 2)
    if mode == FM:
        g = g / np.sqrt(1 + (f / 2122.0) ** 2)
    h = np.roll(np.fft.irfft(g), AF_TAPS // 2)[:AF_TAPS] * np.hanning(AF_TAPS)
    h -= np.hanning(AF_TAPS) * h.sum() / np.hanning(AF_TAPS).sum()
    return np.fft.rfft(h, AF_FFT).astype(np.complex64)


class Demod:
    def __init__(self):
        self._lock = threading.Lock()
        self._todo = deque(maxlen=50)   # (time from which it holds, settings)
        self._set = self._want = None   # (mode, offset, low, high)
        self.squelch = 0                # as on the radio, 0 = off
        self.iq_fix = (1.0, 0.0)        # gain of R, correlation (stream.Balance)
        self._fresh = True
        self._clear()

    def _clear(self):
        self._in = np.zeros((0, 2), np.float32)
        self._z = np.zeros(CH_TAPS - 1, np.complex64)
        self._a = np.zeros(AF_TAPS - 1, np.float32)
        self._late = np.zeros(AHEAD, np.float32)
        self._phase, self._prev = 0.0, 1 + 0j
        self._level, self._hang, self._gain = 0.0, 0.0, 1.0
        self._db, self._open = -120.0, True
        self._last, self._ramp = 0.0, 0.0

    def set(self, mode, offset, low, high, delay=0.0):
        """Listen `offset` Hz above the LO, passing low..high relative to that,
        from `delay` seconds on: a retune shows up in the samples that much later."""
        new = (mode, float(offset), float(low), float(high))
        if new != self._want:
            self._want = new
            with self._lock:
                self._todo.append((time.monotonic() + delay, new))

    def reset(self):
        self._fresh = True

    def process(self, data):
        """Stereo I/Q block -> audio, a multiple of BLOCK samples."""
        if self._fresh:
            self._fresh = False
            self._clear()
        self._in = np.concatenate((self._in, data))
        out = []
        while len(self._in) >= BLOCK:
            out.append(self._block(self._in[:BLOCK]))
            self._in = self._in[BLOCK:]
        return np.concatenate(out) if out else np.zeros(0, np.float32)

    def _block(self, x):
        old = self._set
        now = time.monotonic()
        with self._lock:
            while self._todo and (self._set is None or self._todo[0][0] <= now):
                self._set = self._todo.popleft()[1]
        if self._set is None:
            return np.zeros(BLOCK, np.float32)
        mode, off, low, high = self._set
        if old is None or old[0] != mode:           # nothing of the old mode may leak in
            last = self._last
            keep, db = self._in, self._db
            self._clear()
            self._in, self._last, self._db, old = keep, last, db, None
            self._af, self._ch = audio(mode), channel(low, high)
        l, r = x[:, 0], x[:, 1]
        gain, rho = self.iq_fix
        if (gain, rho) != (1.0, 0.0):
            r = (r / gain - rho * l) / np.sqrt(1 - rho * rho)
        w = -2 * np.pi * off / RATE
        z = ((l + 1j * r) * np.exp(1j * (self._phase + w * np.arange(1, BLOCK + 1)))).astype(np.complex64)
        self._phase = (self._phase + w * BLOCK) % (2 * np.pi)
        buf = np.concatenate((self._z, z))
        self._z = buf[-(CH_TAPS - 1):]
        spec = np.fft.fft(buf, CH_FFT)
        cut = slice(CH_TAPS - 1, CH_TAPS - 1 + BLOCK)
        y = np.fft.ifft(spec * self._ch)[cut]
        if old is not None and old[2:] != (low, high):      # fade over to the new width
            self._ch = channel(low, high)
            t = np.linspace(0, 1, BLOCK, dtype=np.float32)
            y = y * (1 - t) + np.fft.ifft(spec * self._ch)[cut] * t
        self._db = 0.67 * self._db + 0.33 * 10 * np.log10(np.mean(y.real ** 2 + y.imag ** 2) + 1e-12)
        if mode == AM:
            a = np.abs(y)
        elif mode == FM:
            a = np.angle(y * np.conj(np.concatenate(([self._prev], y[:-1])))) * (RATE / (2 * np.pi * FM_DEV))
            self._prev = y[-1]
        else:
            a = y.real
        buf = np.concatenate((self._a, a.astype(np.float32)))
        self._a = buf[-(AF_TAPS - 1):]
        a = np.fft.irfft(np.fft.rfft(buf, AF_FFT) * self._af, AF_FFT)[AF_TAPS - 1:AF_TAPS - 1 + BLOCK]
        if mode not in (FM, DIGU, DIGL):
            a = self._agc(a.astype(np.float32), *AGC.get(mode, AGC_SSB))
        ramp = min(1.0, self._ramp + 0.5) if self._passes() else 0.0
        a = a * np.linspace(self._ramp, ramp, BLOCK, dtype=np.float32)
        self._ramp = ramp
        if old is None:                     # let the last sample of the old mode die out
            a += (self._last - a[0]) * np.exp(-np.arange(BLOCK, dtype=np.float32) / MS)
        self._last = float(a[-1])
        return a.astype(np.float32)

    def _passes(self):
        """True while the audio passes (3 dB hysteresis)."""
        if self.squelch <= 0:
            self._open = True
        else:
            edge = -70.0 + (self.squelch - 1) * 70.0 / 99.0
            self._open = self._db >= edge + (-3.0 if self._open else 3.0)
        return self._open

    def _agc(self, a, decay, hang):
        buf = np.concatenate((self._late, a))
        self._late = buf[-AHEAD:]
        peaks = np.abs(a).reshape(-1, MS).max(1)
        k, lev, g = float(np.exp(-0.001 / decay)), self._level, [self._gain]
        for p in peaks.tolist():
            if p >= lev:
                lev += 0.63 * (p - lev)
                self._hang = hang
            elif self._hang > 0:
                self._hang -= 0.001
            else:
                lev *= k
            g.append(min(AGC_MAX, max(AGC_MIN, AGC_TARGET / max(lev, 1e-9))))
        self._level, self._gain = lev, g[-1]
        t = np.arange(len(a)) / MS
        return buf[:len(a)] * np.interp(t, np.arange(len(g)), g).astype(np.float32)
