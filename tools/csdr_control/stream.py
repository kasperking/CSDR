"""USB audio capture from the radio and the spectrum made from it.

IQ stream: 48 kHz, left + j*right, a signal above the LO at positive frequency
(rx_frame in usb_audio.c swaps the codec slots for that).  The samples are raw:
the radio's own I/Q correction is not in them, so balance() does it here.
Demod stream: the receiver audio, the same in both channels.
"""
import threading

import numpy as np
import sounddevice as sd

RATE = 48000
KEEP = 1 << 16                  # samples kept (1.4 s), above the longest FFT


def find_input():
    for i, d in enumerate(sd.query_devices()):
        if ("CSDR" in d["name"] and d["max_input_channels"] >= 2
                and sd.query_hostapis(d["hostapi"])["name"] == "Windows WASAPI"):
            return i
    raise RuntimeError("no CSDR recording device (check Windows Sound settings)")


class Capture:
    """Keeps the last KEEP stereo samples of the radio's recording device."""

    def __init__(self):
        self._buf = np.zeros((KEEP, 2), np.float32)
        self._lock = threading.Lock()
        self._s = None
        self.count = 0          # samples since start() or flush()
        self.lost = 0           # capture overflows reported by Windows
        self.sink = None        # the recorder takes every block too

    @property
    def active(self):
        return self._s is not None and self._s.active

    def start(self):
        self.stop()
        sd._terminate()         # a list made before a replug misses the radio
        sd._initialize()
        self.flush()
        self._s = sd.InputStream(device=find_input(), samplerate=RATE, channels=2,
                                 dtype="float32", blocksize=960, callback=self._cb)
        self._s.start()

    def stop(self):
        s, self._s = self._s, None
        if s is not None:
            try:
                s.close()
            except sd.PortAudioError:
                pass            # device unplugged

    def _cb(self, data, n, _time, flags):
        if flags.input_overflow:
            self.lost += 1
        self.feed(data)

    def feed(self, data):
        n = len(data)
        with self._lock:
            self._buf[:-n] = self._buf[n:]
            self._buf[-n:] = data
            self.count += n
        if self.sink:
            self.sink(data)

    def flush(self, skip=0):
        """Forget what came in so far and the next `skip` samples."""
        with self._lock:
            self.count = -skip

    def last(self, n):
        with self._lock:
            return self._buf[-n:].copy() if self.count >= n else None


class Balance:
    """Slow estimate of the mixer's gain and phase error (Gram-Schmidt)."""
    ALPHA = 0.05

    def __init__(self):
        self.reset()

    def reset(self):
        self._m = None
        self.fix = (1.0, 0.0)   # gain of R and correlation in use
        self.same = False       # both channels carry one signal: no quadrature

    def __call__(self, x, correct=True):
        x = x - x.mean(0)
        m = np.array([np.mean(x[:, 0] ** 2), np.mean(x[:, 1] ** 2), np.mean(x[:, 0] * x[:, 1])])
        self._m = m if self._m is None else self._m + self.ALPHA * (m - self._m)
        ll, rr, lr = self._m + 1e-20
        rho, gain = lr / np.sqrt(ll * rr), np.sqrt(rr / ll)
        self.same = bool(abs(rho) > 0.9)
        l, r = x[:, 0], x[:, 1]
        # a real mixer is a few percent off; anything larger is the signal itself
        ok = correct and abs(rho) < 0.2 and 0.8 < gain < 1.25
        self.fix = (float(gain), float(rho)) if ok else (1.0, 0.0)
        if ok:
            r = (r / gain - rho * l) / np.sqrt(1 - rho * rho)
        return l + 1j * r


def spectrum(x, max_bins=2048):
    """dBFS spectrum (full-scale tone = 0) and bin width in Hz.  Complex input:
    -24..+24 kHz, real input: 0..24 kHz.  Long FFTs keep the peak of each group
    of bins, so a narrow carrier is not lost on screen."""
    n = len(x)
    w = np.hanning(n).astype(np.float32)
    if np.iscomplexobj(x):
        p = np.abs(np.fft.fftshift(np.fft.fft(x * w))) ** 2 / w.sum() ** 2
    else:
        p = np.abs(np.fft.rfft(x * w))[:n // 2] ** 2 * 4 / w.sum() ** 2
    k = max(1, len(p) // max_bins)
    if k > 1:
        p = p.reshape(-1, k).max(1)
    return 10 * np.log10(p + 1e-16).astype(np.float32), RATE / n * k
