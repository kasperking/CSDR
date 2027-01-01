"""Hamlib "NET rigctl" server, so WSJT-X and others share the radio with this tool.

Same protocol as rigctld 4.7.1 (one command a line, default port 4532), for the
commands those programs use.  Only this computer can connect.  A client that
disconnects while it transmits ends the over.
"""
import socket
import threading

from PySide6.QtCore import QObject, Signal

from link import LinkError

PORT = 4532
EINVAL, ENIMPL, ETIMEOUT, EREJECTED, ENAVAIL = -1, -4, -5, -9, -11

MODES = {1: "LSB", 2: "USB", 3: "CW", 4: "FM", 5: "AM", 6: "PKTUSB", 9: "PKTLSB"}
CODES = {n: c for c, n in MODES.items()}
MODE_BITS = 0x1 | 0x2 | 0x4 | 0x8 | 0x20 | 0x400 | 0x800
L_RFPOWER, L_SWR, L_ALC, L_STRENGTH, L_WATTS = 1 << 12, 1 << 28, 1 << 29, 1 << 30, 1 << 39
LEVELS = {"STRENGTH": lambda s: f"{s['dbm'] + 73}",
          "RFPOWER": lambda s: f"{s['pc'] / 100:g}",
          "SWR": lambda s: f"{s['swr_x100'] / 100:g}",
          "ALC": lambda s: f"{s['alc'] / 100:g}",
          "RFPOWER_METER_WATTS": lambda s: f"{s['fwd_mw'] / 1000:g}"}
# targetable_vfo as in rigctld: with 0 clients switch VFOs around a split SET
DUMP = f"""1
2
0
100000.000000 30000000.000000 {MODE_BITS:#x} -1 -1 0x3 0x1
0 0 0 0 0 0 0
1800000.000000 29700000.000000 {MODE_BITS:#x} 1000 20000 0x3 0x1
0 0 0 0 0 0 0
{MODE_BITS:#x} 1
0 0
0xc0c 3000
0xc0c 2400
0xc0c 0
0x2 500
0x1 8000
0x20 12000
0 0
9999
0
2000
0
0
6 12 18 0
0x0
0x0
{L_RFPOWER | L_SWR | L_ALC | L_STRENGTH | L_WATTS:#x}
{L_RFPOWER:#x}
0x0
0x0
vfo_ops=0x0
ptt_type=0x1
targetable_vfo=0x10c3
has_set_vfo=1
has_get_vfo=1
has_set_freq=1
has_get_freq=1
has_set_conf=0
has_get_conf=0
has_power2mW=0
has_mW2power=0
timeout=2000
rig_model=2
rigctld_version=CSDR Control
done"""

SHORT = {"f": "get_freq", "F": "set_freq", "m": "get_mode", "M": "set_mode", "v": "get_vfo",
         "V": "set_vfo", "t": "get_ptt", "T": "set_ptt", "s": "get_split_vfo",
         "S": "set_split_vfo", "i": "get_split_freq", "I": "set_split_freq",
         "x": "get_split_mode", "X": "set_split_mode", "j": "get_rit", "J": "set_rit",
         "l": "get_level", "L": "set_level", "_": "get_info", "q": "quit", "Q": "quit"}


class Refused(Exception):
    """args[0] = Hamlib error code"""


class Client:
    """One connected program."""

    def __init__(self, server, sock):
        self.link, self.server, self.sock, self.open = server.link, server, sock, True
        self.thread = threading.Thread(target=self.serve, daemon=True)

    def serve(self):
        buf = b""
        try:
            while self.open:
                try:
                    d = self.sock.recv(4096)
                except TimeoutError:        # look at .open again
                    continue
                if not d or len(buf) > 4096:
                    break
                *lines, buf = (buf + d).split(b"\n")
                for line in lines:
                    # a web page in a browser can reach this port too, and its text
                    # must not key the transmitter: HTTP and TLS end here
                    if b" HTTP/" in line or any(c < 32 and c not in b"\t\r" for c in line):
                        return
                    out = self.answer(line.decode("latin1").strip())
                    if out is None:
                        return
                    self.sock.sendall(out.encode("latin1"))
        except OSError:
            pass
        finally:
            self.open = False
            self.link.release(self, why="the program that transmitted has disconnected")
            self.sock.close()
            self.server.gone(self)

    def answer(self, line):
        sep = ""
        if line[:1] and line[0] in "+;|,":
            sep, line = "\n" if line[0] == "+" else line[0], line[1:].lstrip()
        if not line:
            return ""
        if line[0] == "\\":
            name, *args = line[1:].split()
        else:
            name, args = SHORT.get(line[0], ""), line[1:].split()
        if name == "quit":
            return None
        fn = getattr(self, "do_" + name, None)
        try:
            if fn is None:
                raise Refused(ENIMPL)
            out, rc = fn(*args), 0
        except Refused as e:
            out, rc = None, e.args[0]
        except LinkError:
            out, rc = None, ETIMEOUT
        except (ValueError, TypeError, KeyError, OverflowError):    # bad argument, or nothing known yet
            out, rc = None, EINVAL
        if sep:
            vals = [f"{k}: {v}" for k, v in out] if out else []
            head = f"{name}:" + "".join(" " + a for a in args)
            return sep.join([head, *vals, f"RPRT {rc}"]) + "\n"
        if out is None:
            return f"RPRT {rc}\n"
        return "".join(f"{v}\n" for _, v in out)

    # ── state ──────────────────────────────────────────────────────────────
    def _s(self):
        s = self.link.last
        if not self.link.ready or "freq" not in s:
            raise LinkError("no radio")
        return s

    def _cat(self, cmd, check="IF;"):
        self._s()
        self.link.cat(cmd, check)

    def _active(self):
        return 1 if self._s().get("vfo") == 1 else 0

    def _tx_vfo(self):
        return self._active() ^ (1 if self._s().get("split") else 0)

    @staticmethod
    def _vfo(name):
        if name in ("VFOA", "Main", "MainA"):
            return 0
        if name in ("VFOB", "Sub", "SubB"):
            return 1
        raise Refused(EINVAL)

    def _mode(self, code, width):
        """Hamlib: width 0 = the radio's normal one, below 0 = leave it."""
        if code != self._s()["mode"]:
            if self.link.last.get("tx"):
                raise Refused(EREJECTED)
            self._cat(f"MD{code};")
        if width > 0:
            self._cat(f"FW{max(50, min(9999, width)):04d};", "FW;")

    @staticmethod
    def _hz(hz):
        hz = round(float(hz))
        if not 100_000 <= hz <= 30_000_000:
            raise Refused(EINVAL)
        return hz

    # ── commands ───────────────────────────────────────────────────────────
    def do_chk_vfo(self):
        return [("ChkVFO", 0)]

    def do_dump_state(self):
        return [("", DUMP)]

    def do_get_powerstat(self):
        return [("Power Status", 1)]

    def do_get_lock_mode(self):
        return [("Locked", 0), ("", "RPRT 0")]      # rigctld answers both lines

    def do_get_info(self):
        return [("Info", "CSDR " + self.link.version)]

    def do_get_freq(self, *_vfo):
        return [("Frequency", self._s()["freq"])]

    def do_set_freq(self, hz):
        self._cat(f"{'FB' if self._active() else 'FA'}{self._hz(hz):011d};")

    def do_get_mode(self, *_vfo):
        s = self._s()
        return [("Mode", MODES[s["mode"]]), ("Passband", s.get("fw", 3000))]

    def do_set_mode(self, mode, width="-1"):
        if mode == "?":
            return [("", " ".join(CODES))]
        self._mode(CODES[mode], int(float(width)))

    def do_get_vfo(self):
        return [("VFO", "VFOB" if self._active() else "VFOA")]

    def do_set_vfo(self, vfo):
        if vfo != "currVFO" and self._vfo(vfo) != self._active():
            self._cat(f"VS{self._vfo(vfo)};")

    def do_get_vfo_info(self, vfo):
        s = self._s()
        hz = s["fb" if self._vfo(vfo) else "fa"]
        return [("Freq", hz), *self.do_get_mode(), ("Split", int(bool(s.get("split")))), ("SatMode", 0)]

    def do_get_ptt(self):
        return [("PTT", int(bool(self._s().get("tx"))))]

    def do_set_ptt(self, on):
        if int(on):
            self._s()
            if self.link.key(self):
                raise Refused(EREJECTED)
        else:
            self.link.release(self, wait=True)

    def do_get_split_vfo(self):
        return [("Split", int(bool(self._s().get("split")))), ("TX VFO", "VFOB" if self._tx_vfo() else "VFOA")]

    def do_set_split_vfo(self, on, _vfo="VFOB"):
        # the radio transmits on the VFO that is not received
        if bool(int(on)) != bool(self._s().get("split")):
            self._cat(f"SP{int(bool(int(on)))};")

    def do_get_split_freq(self):
        return [("TX Frequency", self._s()["fb" if self._tx_vfo() else "fa"])]

    def do_set_split_freq(self, hz):
        n = "FB" if self._tx_vfo() else "FA"
        self._cat(f"{n}{self._hz(hz):011d};", f"{n};")

    def do_get_split_mode(self):
        return [("TX Mode", MODES[self._s()["mode"]]), ("TX Passband", self._s().get("fw", 3000))]

    def do_set_split_mode(self, mode, _width="-1"):
        if CODES[mode] != self._s()["mode"]:        # one mode for both VFOs
            raise Refused(ENAVAIL)

    def do_get_rit(self):
        s = self._s()
        return [("RIT", s.get("rit", 0) if s.get("rit_on") else 0)]

    def do_set_rit(self, hz):
        hz = int(hz)
        if abs(hz) > 9999:
            raise Refused(EINVAL)
        self._cat(f"RC;{'RU' if hz >= 0 else 'RD'}{abs(hz):05d};RT{int(hz != 0)};")

    def do_get_level(self, name):
        if name == "?":
            return [("", " ".join(LEVELS))]
        if name not in LEVELS:
            raise Refused(ENAVAIL)
        return [("Level Value", LEVELS[name](self._s()))]

    def do_set_level(self, name, value):
        if name != "RFPOWER":
            raise Refused(ENAVAIL)
        self._cat(f"PC{max(5, min(100, round(float(value) * 100))):03d};", "PC;")


class RigServer(QObject):
    changed = Signal(int)               # number of connected programs

    def __init__(self, link):
        super().__init__()
        self.link, self.sock, self.clients, self.lock = link, None, set(), threading.Lock()

    def start(self, port=PORT):
        """Raises OSError when the port is taken (a real rigctld runs)."""
        s = socket.socket()
        try:
            if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
                s.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            s.bind(("127.0.0.1", port))
            s.listen(4)
        except OSError:
            s.close()
            raise
        self.sock = s
        threading.Thread(target=self._accept, args=(s,), daemon=True).start()

    def _accept(self, s):
        while True:
            try:
                c, _ = s.accept()
            except OSError:
                return                      # stopped
            c.settimeout(0.2)
            c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            cl = Client(self, c)
            with self.lock:
                self.clients.add(cl)
            self.changed.emit(len(self.clients))
            cl.thread.start()

    def gone(self, cl):
        with self.lock:
            self.clients.discard(cl)
        self.changed.emit(len(self.clients))

    def stop(self):
        if self.sock:
            self.sock.close()
            self.sock = None
        with self.lock:
            clients = list(self.clients)
        for c in clients:
            c.open = False                  # its thread ends the connection
            self.link.release(c)
        for c in clients:
            c.thread.join(1.0)
