"""Plays the receiver audio on a PC loudspeaker.

The radio and the sound card run on their own clocks, so the samples go through
an interpolator whose rate follows the buffer level: nothing is ever dropped or
repeated in normal running.  The radio itself is never offered as the output:
what the PC plays into it is transmitted when Mic In is USB.
"""
import threading
import time

import numpy as np
import sounddevice as sd

from stream import RATE

TARGET = RATE * 70 // 1000      # samples waiting in the buffer
SIZE = RATE // 2
MAX_PULL = 0.003                # largest rate correction, far above any clock error


def outputs():
    """[(device index, name)], the Windows default first, without the radio."""
    out = []
    for api in sd.query_hostapis():
        if api["name"] == "Windows WASAPI":
            for i in sorted(api["devices"], key=lambda i: i != api["default_output_device"]):
                d = sd.query_devices(i)
                if d["max_output_channels"] > 0 and "CSDR" not in d["name"]:
                    out.append((i, d["name"]))
    return out


class Speaker:
    def __init__(self):
        self._lock = threading.Lock()
        self._s = None
        self._hold = 0.0
        self.mute = True        # transmitting
        self.gain = 1.0
        self.ran_empty = self.overflow = self.late = 0
        self._clear()

    def _clear(self):
        self._buf = np.zeros(0, np.float32)
        self._pos = 1.0         # read position; the interpolator looks one sample back
        self._level, self._g, self._run = float(TARGET), 0.0, False

    @property
    def active(self):
        try:
            return self._s is not None and self._s.active
        except sd.PortAudioError:
            return False

    def start(self, device):
        self.stop()
        with self._lock:
            self._clear()
        ch = min(2, sd.query_devices(device)["max_output_channels"])
        self._s = sd.OutputStream(device=device, samplerate=RATE, channels=ch, dtype="float32",
                                  blocksize=480, latency=0.06, callback=self._cb,
                                  extra_settings=sd.WasapiSettings(auto_convert=True))
        self._s.start()

    def stop(self):
        """Also needed before PortAudio is restarted (Capture.start does that)."""
        s, self._s = self._s, None
        if s is not None:
            try:
                s.close()
            except sd.PortAudioError:
                pass            # device unplugged

    def hold(self, sec):
        """Silence for a while: samples of the old stream are still on the way."""
        self._hold = time.monotonic() + sec

    @property
    def wanted(self):
        return self._s is not None

    def feed(self, data):
        """From the capture thread: demodulated audio, the first channel is used."""
        if self._s is None:
            return
        with self._lock:
            self._buf = np.concatenate((self._buf, data[:, 0]))
            if len(self._buf) > SIZE:           # the output stood still
                self._buf, self._pos = self._buf[-TARGET:], 1.0
                self._level = float(TARGET)
                self.overflow += 1

    def _cb(self, out, n, _time, flags):
        if flags.output_underflow:
            self.late += 1
        out[:] = self.pull(n)[:, None]

    def pull(self, n):
        """The next n samples for the sound card."""
        with self._lock:
            wait = len(self._buf) - self._pos
            if not self._run:
                if wait < TARGET:
                    return np.zeros(n, np.float32)
                self._run, self._level = True, wait
            self._level += 0.02 * (wait - self._level)
            pull = (self._level - TARGET) / TARGET * 0.005
            step = 1.0 + max(-MAX_PULL, min(MAX_PULL, pull))
            p = self._pos + step * np.arange(n)
            k = p.astype(np.int64)
            f = (p - k).astype(np.float32)
            last = len(self._buf) - 3
            short = k[-1] > last
            if short:                           # fade out over what is left
                f[k > last] = 0.0
                k = np.minimum(k, last)
            a, b, c, d = (self._buf[k + i] for i in (-1, 0, 1, 2))
            used = int(k[-1]) - 1
            if short:
                self.ran_empty += 1
                self._buf, self._pos, self._run = self._buf[:0], 1.0, False
            else:
                end = self._pos + step * n
                self._buf, self._pos = self._buf[used:], end - used
        # cubic (Catmull-Rom): flat within 0.1 dB over a voice channel
        x = b + 0.5 * f * (c - a + f * (2 * a - 5 * b + 4 * c - d + f * (3 * (b - c) + d - a)))
        g = 0.0 if short or self.mute or time.monotonic() < self._hold else self.gain
        x = x * np.linspace(self._g, g, n, dtype=np.float32)    # no clicks
        self._g = g
        return np.clip(x, -1.0, 1.0)
