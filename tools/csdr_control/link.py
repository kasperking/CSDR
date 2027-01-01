"""Serial link to the radio: one thread owns the COM port.

CAT (Kenwood TS-2000) text and the 0xFF flash frames share the port, so every
access goes through this thread: user SETs first, then polling, and a flash job
runs alone.

PTT: the transmitter is keyed only by key(), for one owner at a time, and the
radio drops it 1 s after this thread stops renewing it.  The thread renews only
while the owner is alive, and never longer than `tx_limit` seconds.
"""
import queue
import threading
import time

import serial
import serial.tools.list_ports
from PySide6.QtCore import QObject, Signal

import toolproto as tp
from flash_tool import (CMD_BLOCK64_ERASE, CMD_READ, CMD_SECTOR_ERASE, CMD_WRITE,
                        BLOCK64_SIZE, SECTOR_SIZE, FlashProtoError, FlashTool)

USB_ID = (0x0483, 0x5740)
REPLY_S = 0.3
CYCLE_S = 0.1
FREQ_SET_GAP_S = 0.05       # each FA makes the radio retune over I2C

FAST = ("IF;", "SM0;")
SLOW = ("XS;", "FW;", "FA;", "FB;", "AG0;", "SL;", "SQ0;", "NR;", "RL;", "NB;",
        "BC;", "RA;", "XA;", "PC;", "IS;")
# Firmware v1.19+: one STATE request covers IF, SM and these
IN_STATE = ("IF;", "SM0;", "XS;", "FW;", "FA;", "FB;", "MD;", "PC;", "IS;")
TEXT_S = 0.5                # decoded text: the radio keeps 64 characters, over 10 s of CW
DIAG_S = 1.0
MENU_S = 1.0                # settings page: read all values this often
GUI_ALIVE_S = 1.0           # the window must have called beat() within this time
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


class LinkError(Exception):
    pass


class Call:
    """A function another thread wants run on the port."""

    def __init__(self, fn):
        self.fn, self.done, self.dropped = fn, threading.Event(), False
        self.result, self.err = None, None


class Ptt:
    def __init__(self, owner, t0):
        self.owner, self.t0 = owner, t0


class JobFlash(FlashTool):
    """FlashTool on the port that is already open, with a progress callback."""

    def __init__(self, ser, progress):
        self.ser, self._progress, self._done, self.total = ser, progress, 0, 0

    def _send(self, cmd, addr, payload, **kw):
        for left in (3, 2, 1, 0):
            try:
                r = super()._send(cmd, addr, payload, **kw)
                break
            except FlashProtoError as e:
                # firmware before v1.21 fails 1.5 % of the reads while USB audio runs
                if cmd != CMD_READ or "ERR_FLASH" not in str(e) or not left:
                    raise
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
    diag = Signal(object)           # toolproto.diag()
    text = Signal(int, str)         # decoder (0 none, 1 CW, 2 RTTY), new characters
    ptt = Signal(bool, bool, str)   # keyed, by the window (else by another program), why it ended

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
        self.watch_diag, self.zero_diag, self._diag_t = False, False, 0.0
        self._text_t, self._text_src, self._text_at = 0.0, None, {}     # decoder -> write index
        self._calls = queue.Queue()
        self.last, self.ready = {}, False       # state as last read, for other threads
        self._ptt, self.tx_limit = None, 180
        self._gui_ptt, self._beat = False, 0.0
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

    @property
    def proto(self):
        return self._tool["proto"] if self._tool else 0

    @property
    def version(self):
        return self._tool["version"] if self._tool else "(before v1.19)"

    def cat(self, cmd, check):
        """Send CAT SETs and wait until the new state is known (not from the GUI)."""
        def run(ser):
            if cmd[:2] in ("FA", "FB"):
                self._freq_gap()
            self._send_cat(ser, cmd, check)
        self._wait(Call(run))

    def key(self, owner):
        """Transmit for `owner` (it has .open); returns "" or why not."""
        try:
            return self._wait(Call(lambda ser: self._key(ser, owner)))
        except LinkError:
            self.release(owner)             # it may have keyed just as the wait ended
            raise

    def release(self, owner, wait=False, why=""):
        c = Call(lambda ser: self._unkey(ser, why) if self._ptt and self._ptt.owner is owner else None)
        self._wait(c) if wait else self._calls.put(c)

    def beat(self):
        self._beat = time.monotonic()

    def gui_ptt(self, on):
        """The PTT button of the window."""
        self._gui_ptt = on
        self.beat()
        if on:
            self._calls.put(Call(self._key_gui))
        else:
            self.release(self)

    def stop_tx(self):
        """End an over keyed through this tool, whoever keyed it."""
        self._calls.put(Call(lambda ser: self._unkey(ser, "stopped by the operator") if self._ptt else None))

    @property
    def open(self):                         # as a PTT owner: the window
        return self._gui_ptt and time.monotonic() - self._beat < GUI_ALIVE_S

    def _wait(self, c, timeout=2.0):
        self._calls.put(c)
        if not c.done.wait(timeout):
            c.dropped = True                # must not run late, above all not a key-down
            raise LinkError("the radio is busy")
        if c.err:
            raise LinkError(str(c.err))
        return c.result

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

    def _emit(self, new):
        self.last = {**self.last, **new}
        self.state.emit(new)

    def _do_calls(self, ser):
        while not self._calls.empty():
            c = self._calls.get()
            if c.dropped:
                continue
            try:
                c.result = c.fn(ser)
            except tp.NoReply:
                c.err = "the radio did not answer"
            except (serial.SerialException, OSError) as e:
                c.err = e
                raise
            except Exception as e:          # told to the caller, the link goes on
                c.err = str(e) or type(e).__name__
            finally:
                c.done.set()

    def _drop_calls(self):
        while not self._calls.empty():
            c = self._calls.get()
            c.err = "not connected"
            c.done.set()

    # ── PTT ────────────────────────────────────────────────────────────────
    def _key_gui(self, ser):
        if not self._gui_ptt:               # let go before its turn came
            return
        err = self._key(ser, self)
        if err:
            self.ptt.emit(False, True, err)

    def _key(self, ser, owner):
        if self.proto < 2:
            return "needs firmware v1.20 or later"
        if self._ptt:
            return "" if self._ptt.owner is owner else "another program transmits"
        tx, held = tp.ptt(ser, tp.PTT_ON)
        if tx and not held:
            return "the radio already transmits"
        time.sleep(0.03)                    # the radio checks band and protection meanwhile
        tx, held = tp.ptt(ser, tp.PTT_KEEP)
        if not held:
            return "the radio refused to transmit, see its screen"
        self._ptt = Ptt(owner, time.monotonic())
        self._emit({"tx": True})
        self.ptt.emit(True, owner is self, "")
        return ""

    def _unkey(self, ser, why=""):
        gui, self._ptt = self._ptt.owner is self, None
        try:
            tx, _ = tp.ptt(ser, tp.PTT_OFF)
            self._emit({"tx": tx})
        except tp.NoReply:
            pass                            # no longer renewed: the radio ends it by itself
        self.ptt.emit(False, gui, why)

    def _keep_ptt(self, ser):
        p = self._ptt
        if not p:
            return
        if not p.owner.open:
            self._unkey(ser, "the program that transmitted is gone")
        elif self.tx_limit and time.monotonic() - p.t0 > self.tx_limit:
            self._unkey(ser, "time limit reached")
        elif not tp.ptt(ser, tp.PTT_KEEP)[1]:
            self._ptt = None
            self.ptt.emit(False, p.owner is self, "ended by the radio, see its screen")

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
        self._emit({"can_ptt": self.proto >= 2, "proto": self.proto})
        return True

    def _menu_poll(self, ser):
        self._menu_t = time.monotonic()
        try:
            for it in self._items:
                if it.label in LIVE_ITEMS:
                    new = tp.menu_item(ser, it.slot)
                    if new:
                        self.menu_item.emit(new)
            self.menu_values.emit(dict(enumerate(tp.menu_values(ser, self._tool["slots"]))))
        except tp.NoReply:
            pass                            # STATE decides whether the radio is there

    def _tool_poll(self, ser):
        """Diagnostics and decoded text, firmware v1.21 or later."""
        now = time.monotonic()
        try:
            if now - self._text_t >= TEXT_S:
                self._text_t = now
                src, head, s = tp.text(ser)
                new = s
                if src in self._text_at:
                    n = (head - self._text_at[src]) % 64
                    new = s[-n:] if n else ""
                self._text_at[src] = head
                if new or src != self._text_src:
                    self._text_src = src
                    self.text.emit(src, new)
            if self.zero_diag or (self.watch_diag and now - self._diag_t >= DIAG_S):
                self._diag_t, zero = now, self.zero_diag
                d = tp.diag(ser, zero)
                self.zero_diag = self.zero_diag and not zero    # asked again without an answer
                self.diag.emit(d)
        except tp.NoReply:
            pass                            # STATE decides whether the radio is there

    def _run(self):
        while not self._stop.is_set():
            port = self._want
            if port is None:
                self._say("off", "Not connected")
                self._fail_jobs("not connected")
                self._drop_calls()
                self._stop.wait(0.1)
                continue
            try:
                ser = self._open(port, 115200, timeout=REPLY_S, write_timeout=1)
            except (serial.SerialException, OSError) as e:
                busy = "PermissionError" in str(e)
                self._say("off", f"{port} is in use by another program" if busy
                          else f"{port}: waiting for the radio")
                self._fail_jobs("not connected")
                self._drop_calls()
                self._stop.wait(1.0)
                continue
            try:
                self._session(ser, port)
            except (serial.SerialException, OSError):
                self._say("off", f"{port}: connection lost")
                self._stop.wait(0.5)
            except Exception as e:          # this thread must live: connect again
                self._say("off", f"{port}: unexpected answer ({type(e).__name__}), connecting again")
                self._stop.wait(0.5)
            finally:
                self.ready = False
                if self._ptt:               # the radio ends the over by itself
                    gui, self._ptt = self._ptt.owner is self, None
                    self.ptt.emit(False, gui, "connection lost")
                self._drop_calls()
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
        self._text_src, self._text_at, self._diag_t = None, {}, 0.0
        self.last = {}
        with self._lock:
            self._sets.clear()
        fast, slow_q = FAST, SLOW
        todo = []
        while not self._stop.is_set() and self._want == port:
            t0 = time.monotonic()
            if not self._jobs.empty():
                if self._ptt:
                    self._fail_jobs("not while transmitting")
                else:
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
            self._do_calls(ser)
            try:
                self._keep_ptt(ser)
            except tp.NoReply:
                pass                        # asked again in the next round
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
                if self._sets or not self._calls.empty():
                    break                           # the operator comes first
            if "xs" in new and self._first_xs is None:
                self._first_xs = new["xs"]
            if new:
                self._emit(new)
            self.ready = missed < 3 and not new.get("usb_off")
            if self._tool and self.watch_menu and not missed \
                    and time.monotonic() - self._menu_t >= MENU_S:
                self._menu_poll(ser)
            if self.proto >= 3 and not missed:
                self._tool_poll(ser)
            if not todo or missed >= 3 or new.get("usb_off"):
                self._nap(CYCLE_S - (time.monotonic() - t0))
        if self._ptt:
            self._unkey(ser, "disconnected")
        # other programs expect the stream as it was before this tool
        if self._first_xs is not None:
            ser.write(f"XS{self._first_xs};".encode())
            ser.flush()
            time.sleep(0.05)

    def _nap(self, s):
        end = time.monotonic() + s
        while time.monotonic() < end and not self._sets and self._jobs.empty() \
                and self._calls.empty() and not self._stop.is_set():
            time.sleep(0.005)

    def _do_sets(self, ser):
        with self._lock:
            sets, self._sets = self._sets, {}
        for key, (cmd, check) in sets.items():
            if key[0] == "menu":
                self._set_menu(ser, cmd, check)
                continue
            if key == "freq":
                self._freq_gap()
            self._send_cat(ser, cmd, check)

    def _freq_gap(self):
        time.sleep(max(0.0, self._last_fset + FREQ_SET_GAP_S - time.monotonic()))
        self._last_fset = time.monotonic()

    def _send_cat(self, ser, cmd, check):
        ser.write(cmd.encode())
        if self._tool:              # STATE overtakes CAT in the radio: wait for CAT to get there
            self._query(ser, "TQ;")
        new = {}
        self._ask(ser, check, new)
        if new:
            self._emit(new)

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
