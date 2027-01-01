"""Backup file of the radio's flash areas, and the flash jobs that make and restore it.

The file is a zip: meta.json and one .bin for each area.
"""
import hashlib
import json
import os
import time
import zipfile

import toolproto as tp

# name -> (address, length, text, belongs to this one radio)
AREAS = {
    "settings": (0x000000, 0x4000, "Settings (also PA bias and protection limits)", True),
    "calibration": (0x004000, 0x4000, "Calibration", True),
    "atu": (0x069000, 0x1000, "Antenna tuner memory", True),
    "swr": (0x06A000, 0x1000, "SWR calibration", True),
    "logo": (0x008000, 0x4B000, "Boot logo", False),
}
RADIO_AREAS = tuple(n for n in AREAS if n != "logo")
AUTO_DIR = os.path.join(os.environ.get("LOCALAPPDATA", os.path.expanduser("~")), "csdr_backup")


class BadFile(Exception):
    pass


def size(names):
    return sum(AREAS[n][1] for n in names)


def read_areas(tool, names):
    return {n: tool.read(*AREAS[n][:2]) for n in names}


def save(path, data, meta):
    meta = dict(meta, format=1, created=time.strftime("%Y-%m-%d %H:%M:%S"),
                areas={n: dict(addr=AREAS[n][0], length=len(b), sha256=hashlib.sha256(b).hexdigest())
                       for n, b in data.items()})
    tmp = path + ".tmp"
    with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("meta.json", json.dumps(meta, indent=1))
        for n, b in data.items():
            z.writestr(n + ".bin", b)
    os.replace(tmp, path)


def load(path):
    """(meta, area -> bytes), everything checked; BadFile when it is not intact."""
    try:
        with zipfile.ZipFile(path) as z:
            meta = json.loads(z.read("meta.json"))
            if meta["format"] != 1:
                raise BadFile("made by a newer version of this program")
            data = {}
            for n, a in meta["areas"].items():
                if n not in AREAS:
                    continue
                if (a["addr"], a["length"]) != AREAS[n][:2] or z.getinfo(n + ".bin").file_size != a["length"]:
                    raise BadFile(f"{n}: wrong size or address")
                data[n] = z.read(n + ".bin")
                if hashlib.sha256(data[n]).hexdigest() != a["sha256"]:
                    raise BadFile(f"{n}: damaged")
    except BadFile:
        raise
    except (OSError, zipfile.BadZipFile, KeyError, ValueError, TypeError, AttributeError) as e:
        raise BadFile(f"not a CSDR backup file ({type(e).__name__})") from e
    if not data:
        raise BadFile("the file is empty")
    return meta, data


def auto_path(why):
    os.makedirs(AUTO_DIR, exist_ok=True)
    return os.path.join(AUTO_DIR, time.strftime(f"{why}_%Y-%m-%d_%H%M%S.csdrbak"))


def write_areas(tool, data):
    """Write, compare, then restart the radio: it reads these areas only at boot and
    would write its old settings over them at the next change."""
    for attempt in (1, 2):
        wrong = []
        for n, b in data.items():
            a = AREAS[n][0]
            if tool.read(a, len(b)) == b:
                continue
            tool.erase_range(a, len(b), verbose=False)
            tool.write_binary(a, b, verbose=False)
        for n, b in data.items():           # the radio may have saved meanwhile
            if tool.read(AREAS[n][0], len(b)) != b:
                wrong.append(n)
        if not wrong:
            break
    if wrong:
        raise RuntimeError("read back different: " + ", ".join(wrong) + ".  Restore again before "
                           "switching the radio off")
    for _ in range(20):
        if tp.restart(tool.ser):
            return "written and verified, the radio restarts"
        time.sleep(0.1)
    raise RuntimeError("written, but the radio did not restart: it transmits or saves. Restore again")
