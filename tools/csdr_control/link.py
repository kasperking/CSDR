"""Serial link to the radio: one thread owns the COM port.

CAT (Kenwood TS-2000) text and the 0xFF flash frames share the port, so every
access goes through this thread: user SETs first, then polling, and a flash job
runs alone.  This module never keys the transmitter.
"""
import queue
import threading
import time

import serial
import serial.tools.list_ports
from PySide6.QtCore import QObject, Signal

import toolproto as tp
from flash_tool import (CMD_BLOCK64_ERASE, CMD_READ, CMD_SECTOR_ERASE, CMD_WRITE,
                        BLOCK64_SIZE, SECTOR_SIZE, FlashTool)

USB_ID = (0x0483, 0x5740)
REPLY_S = 0.3
CYCLE_S = 0.1
FREQ_SET_GAP_S = 0.05       # each FA makes the radio retune over I2C

FAST = ("IF;", "SM0;")
SLOW = ("XS;", "FW;", "FA;", "FB;", "AG0;", "SL;", "SQ0;", "NR;", "RL;", "NB;",
        "BC;", "RA;", "XA;", "PC;", "IS;")
# Firmware v1.19+: one STATE request covers IF, SM and these
IN_STATE = ("IF;", "SM0;", "XS;", "FW;", "FA;", "FB;", "MD;", "PC;", "IS;")
MENU_S = 1.0                # settings page: read all values this often
LIVE_ITEMS = ("BW", "RF Power", "MCU Temp")     # limits or text that change

NO_REPLY = ("No reply: the radio shows a full-screen page (FT8, Calibration, SWR Scan) "
            "or its USB setting is Off")


def radio_ports():
    """(device, description, is_radio) of every port, radios first."""
    out = [(p.device, p.description, (p.vid, p.pid) == USB_ID)
           for p in serial.tools.list_ports.comports()]
    return sorted(out, key=lambda p: (not p[2], p[0]))


def smeter_dbm(raw):
    """Inverse of cat_build_SM: S9 (-73 dBm) at 15, 4 dB a step, 2 dB below S1."""
    return -73 + (raw - 15) * 4 if raw >= 3 else -121 + (raw - 3) * 2


def parse(reply):
    """State fields in one CAT reply ('' or an unknown one gives {})."""
    op, arg = reply[:2], reply[2:].rstrip(";")
    try:
        if op == "IF" and len(reply) == 38:
            return dict(freq=int(reply[2:13]), rit=int(reply[17:23]), rit_on=reply[23] == "1",
                        tx=reply[28] == "1", mode=int(reply[29]), vfo=int(reply[30]),
                        split=reply[32] == "1")
        if op in ("FA", "FB"):
            return {op.lower(): int(arg)}
        if op == "SM":
            return dict(dbm=smeter_dbm(int(arg[1:])))
        if op in ("AG", "SQ"):
            return {op.lower(): round(int(arg[1:]) * 100 / 255)}
        if op == "IS":
            return dict(shift=int(arg[1:]))
        if op in ("XS", "FW", "SL", "NR", "RL", "NB", "BC", "XA", "PC"):
            return {op.lower(): int(arg)}
        if op == "RA":
            return dict(ra=int(arg[:2]))
    except (ValueError, IndexError):
        pass
    return {}


class JobFlash(FlashTool):
    """FlashTool on the port that is already open, with a progress callback."""

    def __init__(self, ser, progress):
        self.ser, self._progress, self._done, self.total = ser, progress, 0, 0

    def _send(self, cmd, addr, payload, **kw):
        r = super()._send(cmd, addr, payload, **kw)
        self._done += {CMD_READ: kw.get("wire_dlen", 0), CMD_WRITE: len(payload),
                       CMD_SECTOR_ERASE: SECTOR_SIZE, CMD_BLOCK64_ERASE: BLOCK64_SIZE}.get(cmd, 0)
        if self.total:
            self._progress(min(100, self._done * 100 // self.total))
        return r


class Link(QObject):
    state = Signal(dict)            # changed fields
    status = Signal(str, str)       # "ok" | "busy" | "off", text
    progress = Signal(int)
    job_done = Signal(str, object, str)     # name, result, error ("" = none)
    menu = Signal(list)             # all items of the radio's menu; [] = not available
    menu_item = Signal(object)      # one item whose limits or text may have changed
    menu_values = Signal(object)    # dict slot -> value (Signal(dict) takes str keys only)
    menu_reply = Signal(int, str)   # slot, error

    def __init__(self, opener=serial.Serial):
        super().__init__()
        self._open = opener
        self._lock = threading.Lock()
        self._sets, self._jobs = {}, queue.Queue()
        self._want, self._stop, self._last_fset = None, threading.Event(), 0.0
        self._first_xs = None
        self._st = None
        self._tool, self._items = None, []      # HELLO answer: dict, False = old firmware
        self.watch_menu = False                 # set by the GUI while the page is visible
        self._menu_t = 0.0
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    # ── called from the GUI ────────────────────────────────────────────────
    def connect_to(self, port):
        self._want = port

    def disconnect_port(self):
        self._want = None

    def set(self, key, cmd, check):
        """Queue a SET; a newer one with the same key replaces it.  `check` is
        the query that reads the value back."""
        with self._lock:
            self._sets[key] = (cmd, check)

    def set_menu(self, slot, value):
        with self._lock:
            self._sets[("menu", slot)] = (slot, value)

    def job(self, name, fn):
        """Run fn(JobFlash) with the port to itself."""
        self._jobs.put((name, fn))

    def close(self):
        self._stop.set()
        self._thread.join(3)

    # ── link thread ────────────────────────────────────────────────────────
    def _say(self, st, text):
        if (st, text) != self._st:
            self._st = (st, text)
            self.status.emit(st, text)

    def _query(self, ser, cmd):
        ser.timeout = REPLY_S
        ser.reset_input_buffer()
        ser.write(cmd.encode())
        end = time.monotonic() + REPLY_S
        while time.monotonic() < end:
            r = ser.read_until(b";").decode("latin1")
            if r[:2] == cmd[:2] and r.endswith(";"):
                return r
            if not r or r == "?;":
                break
        return ""

    def _ask(self, ser, q, new):
        """One poll step into `new`; False = the radio did not answer."""
        if q == "STATE" or (self._tool and q in IN_STATE):
            try:
                new.update(tp.state(ser))
                return True
            except tp.NoReply:
                return False
        r = self._query(ser, q)
        new.update(parse(r))
        return bool(r)

    def _hello(self, ser):
        """Which commands this firmware has; False = no answer."""
        try:
            self._tool = tp.hello(ser) or False
            if self._tool:
                items = [tp.menu_item(ser, i) for i in range(self._tool["slots"])]
                self._items = [i for i in items if i]
        except tp.NoReply:
            self._tool = None
            return False
        self.menu.emit(self._items)
        return True

    def _menu_poll(self, ser):
        self._menu_t = time.monotonic()
        try:
            for it in self._items:
                if it.label in LIVE_ITEMS:
                    self.menu_item.emit(tp.menu_item(ser, it.slot))
            self.menu_values.emit(dict(enumerate(tp.menu_values(ser, self._tool["slots"]))))
        except tp.NoReply:
            pass                            # STATE decides whether the radio is there

    def _run(self):
        while not self._stop.is_set():
            port = self._want
            if port is None:
                self._say("off", "Not connected")
                self._fail_jobs("not connected")
                self._stop.wait(0.1)
                continue
            try:
                ser = self._open(port, 115200, timeout=REPLY_S, write_timeout=1)
            except (serial.SerialException, OSError) as e:
                busy = "PermissionError" in str(e)
                self._say("off", f"{port} is in use by another program" if busy
                          else f"{port}: waiting for the radio")
                self._fail_jobs("not connected")
                self._stop.wait(1.0)
                continue
            try:
                self._session(ser, port)
            except (serial.SerialException, OSError):
                self._say("off", f"{port}: connection lost")
                self._stop.wait(0.5)
            finally:
                try:
                    ser.close()
                except (serial.SerialException, OSError):
                    pass

    def _fail_jobs(self, why):
        while not self._jobs.empty():
            self.job_done.emit(self._jobs.get()[0], None, why)

    def _session(self, ser, port):
        self._first_xs, missed, slow = None, 0, 0
        self._tool, self._items, self._menu_t = None, [], 0.0
        with self._lock:
            self._sets.clear()
        fast, slow_q = FAST, SLOW
        todo = []
        while not self._stop.is_set() and self._want == port:
            t0 = time.monotonic()
            if not self._jobs.empty():
                self._job(ser)
                continue
            if self._tool is None:
                if self._hello(ser):
                    if self._tool:
                        fast, slow_q = ("STATE",), tuple(q for q in SLOW if q not in IN_STATE)
                    # everything once, so the window shows the radio as it is
                    todo = list(fast + slow_q)
                else:
                    self._say("busy", NO_REPLY)
                    self._nap(CYCLE_S)
                    continue
            self._do_sets(ser)
            if not todo:
                todo = list(fast) + [slow_q[slow % len(slow_q)]]
                slow += 1
            new = {}
            while todo:
                if self._ask(ser, todo.pop(0), new):
                    missed = 0
                    if new.get("usb_off"):
                        self._say("busy", "USB is switched off in the radio's System menu")
                        todo = list(fast + slow_q)
                        break
                    self._say("ok", f"{port} connected" + (
                        f", firmware {self._tool['version']}" if self._tool else ""))
                else:
                    missed += 1
                    if missed >= 3:
                        todo = list(fast + slow_q)  # re-read all when it is back
                        self._say("busy", NO_REPLY)
                        break
                if self._sets:
                    break                           # the operator comes first
            if "xs" in new and self._first_xs is None:
                self._first_xs = new["xs"]
            if new:
                self.state.emit(new)
            if self._tool and self.watch_menu and not missed \
                    and time.monotonic() - self._menu_t >= MENU_S:
                self._menu_poll(ser)
            if not todo or missed >= 3 or new.get("usb_off"):
                self._nap(CYCLE_S - (time.monotonic() - t0))
        # other programs expect the stream as it was before this tool
        if self._first_xs is not None:
            ser.write(f"XS{self._first_xs};".encode())
            ser.flush()
            time.sleep(0.05)

    def _nap(self, s):
        end = time.monotonic() + s
        while time.monotonic() < end and not self._sets and self._jobs.empty() \
                and not self._stop.is_set():
            time.sleep(0.005)

    def _do_sets(self, ser):
        with self._lock:
            sets, self._sets = self._sets, {}
        for key, (cmd, check) in sets.items():
            if key[0] == "menu":
                self._set_menu(ser, cmd, check)
                continue
            if key == "freq":
                time.sleep(max(0.0, self._last_fset + FREQ_SET_GAP_S - time.monotonic()))
                self._last_fset = time.monotonic()
            ser.write(cmd.encode())
            if self._tool:          # STATE overtakes CAT in the radio: wait for CAT to get there
                self._query(ser, "TQ;")
            new = {}
            self._ask(ser, check, new)
            if new:
                self.state.emit(new)

    def _set_menu(self, ser, slot, value):
        err = "not available"
        if self._tool:
            try:
                _, err = tp.menu_set(ser, slot, value)
            except tp.NoReply:
                err = "the radio did not answer"
        self.menu_reply.emit(slot, err)
        if self._tool:
            self._menu_poll(ser)

    def _job(self, ser):
        name, fn = self._jobs.get()
        result, err = None, ""
        try:
            result = fn(JobFlash(ser, self.progress.emit))
        except (serial.SerialException, OSError) as e:
            self.job_done.emit(name, None, str(e))
            raise
        except Exception as e:              # shown to the user, the link goes on
            err = str(e) or type(e).__name__
        self.job_done.emit(name, result, err)
