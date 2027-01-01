"""PC tool commands of the radio (0xFF frames, see BSP/Inc/usb_flash_proto.h)."""
import struct
from collections import namedtuple

HELLO, STATE, MENU_INFO, MENU_VALUES, MENU_SET, PTT = 0x10, 0x11, 0x12, 0x13, 0x14, 0x15
DIAG, TEXT, RESTART = 0x16, 0x17, 0x18
PTT_OFF, PTT_ON, PTT_KEEP = 0, 1, 2     # the radio drops PTT 1 s after the last ON or KEEP
OK, ERR_CMD = 0, 4
ERRORS = {2: "no such setting", 5: "not now: the radio transmits or its menu is open",
          6: "value not accepted"}
VALUES_MAX = 60
T_BOOL, T_INT, T_ENUM, T_ACTION, T_GROUP, T_INFO, T_TIME = range(7)     # MenuItemType_t

# CSDR_RemoteState_t (csdr_app.h)
_STATE = struct.Struct("<6Ii4h2H2hH7B")
# CSDR_RemoteDiag_t
_DIAG = struct.Struct("<5I19II6I7I2I2B")
_NAMES = ("freq other lo bw sl_hz fwd_mw marker rit shift dbm10 pitch swr_x100 supply_mv "
          "pa_temp_c10 mcu_temp flags mode band vfo att_x2 pc alc cpu").split()
# SDR_Mode_t -> CAT mode code; DIGU/DIGL keep the codes that set them
_MODE = (5, 4, 2, 1, 3, 6, 9)
NONE16 = -32768

Item = namedtuple("Item", "slot type parent rank min max step label suffix strings")


class NoReply(Exception):
    pass


def request(ser, cmd, addr=0, payload=b"", dlen=None, timeout=0.3):
    """(status, data); NoReply when the radio does not answer."""
    n = len(payload) if dlen is None else dlen
    ser.timeout = timeout
    ser.reset_input_buffer()
    ser.write(bytes([0xFF, cmd]) + addr.to_bytes(3, "big") + n.to_bytes(2, "big") + payload)
    h = ser.read(4)
    if len(h) < 4 or h[0] != 0xFF:
        raise NoReply
    n = h[2] << 8 | h[3]
    data = ser.read(n) if n else b""
    if len(data) < n:
        raise NoReply
    return h[1], data


def hello(ser):
    """dict(version, date, slots, proto), or None for firmware without these commands."""
    st, d = request(ser, HELLO)
    if st != OK:
        return None
    text = d[3:].split(b"\0")
    if len(text) < 2:                       # the late answer to something else
        raise NoReply
    if d[0] < 1 or d[2] < _STATE.size:
        return None
    return dict(version=text[0].decode("latin1"), date=text[1].decode("latin1"), slots=d[1], proto=d[0])


def state(ser):
    st, d = request(ser, STATE)
    if st != OK or len(d) < _STATE.size:
        raise NoReply
    s = dict(zip(_NAMES, _STATE.unpack(d[:_STATE.size])))
    if s["mode"] >= len(_MODE):
        raise NoReply
    f = s.pop("flags")
    for bit, name in enumerate("tx tune rit_on split iq track cw_rev menu ovl usb_off".split()):
        s[name] = bool(f >> bit & 1)
    s["xs"] = 0 if s.pop("iq") else 1
    s["mode"] = _MODE[s["mode"]]
    s["dbm"] = round(s.pop("dbm10") / 10)
    other = s.pop("other")
    s["fa"], s["fb"] = (other, s["freq"]) if s["vfo"] else (s["freq"], other)
    bw = s.pop("bw")
    s["fw"] = bw if s["mode"] in (3, 4, 5) else max(0, bw - s["sl_hz"])
    return s


def ptt(ser, op):
    """(transmitting, this over is held by the PC)."""
    st, d = request(ser, PTT, op)
    if st != OK or not d:
        raise NoReply
    return bool(d[0] & 1), bool(d[0] & 2)


def diag(ser, zero=False):
    """Dict of CSDR_RemoteDiag_t; zero: the audio peaks start again after this answer."""
    st, d = request(ser, DIAG, int(zero))
    if st != OK or len(d) < _DIAG.size:
        raise NoReply
    v = _DIAG.unpack(d[:_DIAG.size])
    return dict(uptime_ms=v[0], uid="%08X%08X%08X" % v[1:4], cyc_per_us=v[4], audio=v[5:24],
                sai_lost=v[24], usb=v[25:31], crash=v[31:38], stack_free=v[38], hw_faults=v[39],
                pa_state=v[40], pa_fault=v[41], zeroed=zero)


def text(ser):
    """(source: 0 none, 1 CW, 2 RTTY; write index modulo 64; last characters)."""
    st, d = request(ser, TEXT)
    if st != OK or len(d) < 68:
        raise NoReply
    return d[0], d[1], d[4:4 + d[2]].decode("latin1")


def restart(ser):
    """Restart without saving; False = not now."""
    return request(ser, RESTART)[0] == OK


def menu_item(ser, slot):
    st, d = request(ser, MENU_INFO, slot)
    if st != OK:
        return None
    text = [t.decode("latin1") for t in d[16:].split(b"\0")]
    if len(text) < 2 or d[0] > T_TIME or len(text) < 2 + d[3]:
        raise NoReply                       # the late answer to something else
    typ, parent, rank, n = struct.unpack_from("<BbBB", d)
    lo, hi, step = struct.unpack_from("<3i", d, 4)
    return Item(slot, typ, parent, rank, lo, hi, step, text[0], text[1], tuple(text[2:2 + n]))


def menu_values(ser, slots):
    out = []
    while len(out) < slots:
        n = min(VALUES_MAX, slots - len(out))
        st, d = request(ser, MENU_VALUES, len(out), dlen=n)
        if st != OK or len(d) != 4 * n:
            raise NoReply
        out += struct.unpack(f"<{n}i", d)
    return out


def menu_set(ser, slot, value):
    """(value now in the radio or None, error text)."""
    st, d = request(ser, MENU_SET, slot, struct.pack("<i", value), timeout=1.0)
    if st != OK:
        return None, ERRORS.get(st, f"error {st}")
    if len(d) != 4:
        raise NoReply
    return struct.unpack("<i", d)[0], ""
