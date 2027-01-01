"""Writes the captured audio to a WAV file, from its own thread."""
import os
import queue
import threading
import time
import wave

import numpy as np

from stream import RATE

MAX_BYTES = 4_000_000_000           # WAV sizes are 32 bits


class Recorder:
    def __init__(self):
        self.path, self.error, self.samples = "", "", 0
        self._q = self._t = None

    @property
    def active(self):
        return self._t is not None and self._t.is_alive()

    def start(self, folder, khz, kind, stereo):
        """kind: mode name, or IQ.  SDR programs take the centre from ..._<n>kHz_...wav"""
        os.makedirs(folder, exist_ok=True)
        self.path = os.path.join(
            folder, time.strftime("CSDR_%Y%m%d_%H%M%SZ_", time.gmtime()) + f"{khz}kHz_{kind}.wav")
        self.error, self.samples = "", 0
        f = wave.open(self.path, "wb")
        f.setnchannels(2 if stereo else 1)
        f.setsampwidth(2)
        f.setframerate(RATE)
        self._q = queue.Queue()
        self._t = threading.Thread(target=self._run, args=(f, self._q, stereo), daemon=True)
        self._t.start()

    def feed(self, data):
        """From the audio thread: only queue a copy."""
        q = self._q
        if q is not None:
            q.put(data.copy())

    def stop(self):
        q, self._q = self._q, None
        if q is not None:
            q.put(None)
            self._t.join(5)

    def _run(self, f, q, stereo):
        try:
            with f:
                while (d := q.get()) is not None:
                    if not stereo:          # both channels are the same
                        d = d[:, :1]
                    f.writeframesraw((np.clip(d, -1, 32767 / 32768) * 32768).astype("<i2").tobytes())
                    self.samples += len(d)
                    if self.samples * d.shape[1] * 2 > MAX_BYTES:
                        self.error = "file full"
                        break
        except OSError as e:
            self.error = str(e)
        if self._q is q:
            self._q = None
