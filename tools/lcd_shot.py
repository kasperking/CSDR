"""Screenshot of the running radio's LCD, read back from the panel's own GRAM.

Needs a firmware built with LCD_SHOT_ENABLE 1 (lcd_bus_fmc.h) and LCD_RD wired.
SWD HOTPLUG: the core is neither reset nor halted.  Drawing is paused
(dbg_disable_lcd_dma) while the rows are copied.

  python tools/lcd_shot.py out.png [--scale 2]
"""
import argparse
import os
import subprocess
import tempfile
import time

import numpy as np
from PIL import Image

import audio_diag as ad

W, H = 480, 320


def fetch(addr, nbytes):
    path = os.path.join(tempfile.mkdtemp(), "m.bin")
    ad.cli("-u", hex(addr), hex(nbytes), path)
    data = np.fromfile(path, "<u2")
    os.remove(path)
    return data


def pause(on):
    ad.cli("-w8", hex(ad.sym("dbg_disable_lcd_dma")), "0x01" if on else "0x00")


def shot():
    """320 x 480 array of RGB565."""
    bad = ad.sym("g_lcd_shot_bad")
    n0 = ad.r32(bad)[0]
    pause(True)
    try:
        px = copy_gram()
    finally:
        pause(False)
    n = ad.r32(bad)[0] - n0
    if n:
        print("%d runs of 16 px did not read back the same twice" % n)
    return px


def copy_gram():
    req, buf = ad.sym("g_lcd_shot_req"), ad.sym("g_lcd_shot_buf")
    halves = []
    for part in (1, 2):
        subprocess.run([ad.CLI, "-c", "port=SWD", "mode=HOTPLUG", "-w32", hex(req), hex(part)],
                       capture_output=True)   # may be cleared before the CLI verifies it
        t0 = time.time()
        while ad.r32(req)[0] != 0:
            if time.time() - t0 > 5:
                raise RuntimeError("the firmware does not answer the request")
        halves.append(fetch(buf, W * H))
    return np.concatenate(halves).reshape(H, W)


def to_rgb(px):
    px = px.astype(np.uint32)
    r, g, b = px >> 11, (px >> 5) & 63, px & 31
    return np.stack([r * 255 // 31, g * 255 // 63, b * 255 // 31], -1).astype(np.uint8)


def save(px, path, scale=1):
    im = Image.fromarray(to_rgb(px))
    if scale > 1:
        im = im.resize((W * scale, H * scale), Image.NEAREST)
    im.save(path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--scale", type=int, default=1)
    a = ap.parse_args()
    save(shot(), a.out, a.scale)


if __name__ == "__main__":
    main()
