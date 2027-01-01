"""Logbook page: callsign and grid, the radio's clock, and the FT8 contacts kept in
the radio's flash, which can be saved as an ADIF file for LoTW, QRZ, Club Log ..."""
import os
import re
import time
from calendar import timegm
from datetime import datetime

from PySide6.QtCore import Qt, QStandardPaths, Signal
from PySide6.QtWidgets import (QAbstractItemView, QFileDialog, QGroupBox, QHBoxLayout, QHeaderView,
                               QInputDialog, QLabel, QLineEdit, QMessageBox, QPushButton,
                               QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

import backup
import toolproto as tp

COLS = ("Date", "UTC", "Call", "Grid", "Band", "MHz", "Sent", "Received", "My call", "My grid")
BANDS = (("160m", 1.8, 2.0), ("80m", 3.5, 4.0), ("60m", 5.06, 5.45), ("40m", 7.0, 7.3),
         ("30m", 10.1, 10.15), ("20m", 14.0, 14.35), ("17m", 18.068, 18.168), ("15m", 21.0, 21.45),
         ("12m", 24.89, 24.99), ("10m", 28.0, 29.7))
DAY = 86400                     # a time below this is a time of day: the radio had no date
NEEDS = "The logbook needs firmware v1.26 or later"


def band(hz):
    return next((n for n, lo, hi in BANDS if lo <= hz / 1e6 <= hi), "")


def call_ok(s):
    """As FT8_CallsignOk in the radio."""
    return bool(re.fullmatch(r"[A-Z0-9/]{3,11}", s) and re.search("[A-Z]", s) and re.search("[0-9]", s)
                and not grid_ok(s))


def grid_ok(s):
    return bool(re.fullmatch("[A-R]{2}[0-9]{2}", s))


def adif(records, version, no_date=None):
    """ADIF text; contacts without a date get the day number no_date, or are left out."""
    out = [f"FT8 contacts of a CSDR radio, {version}\n<ADIF_VER:5>3.1.4 <PROGRAMID:12>CSDR Control <EOH>\n"]
    for r in records:
        on, off = r.t_on, r.t_off
        if on < DAY:
            if no_date is None:
                continue
            on, off = no_date * DAY + on, no_date * DAY + off + (DAY if off < on else 0)
        on, off = time.gmtime(on), time.gmtime(off)
        f = [("CALL", r.call), ("GRIDSQUARE", r.grid), ("MODE", "FT8"),
             ("RST_SENT", f"{r.sent:+03d}"), ("RST_RCVD", f"{r.rcvd:+03d}"),
             ("QSO_DATE", time.strftime("%Y%m%d", on)), ("TIME_ON", time.strftime("%H%M%S", on)),
             ("QSO_DATE_OFF", time.strftime("%Y%m%d", off)), ("TIME_OFF", time.strftime("%H%M%S", off)),
             ("BAND", band(r.hz)), ("FREQ", f"{r.hz / 1e6:.6f}"),
             ("STATION_CALLSIGN", r.my_call), ("MY_GRIDSQUARE", r.my_grid)]
        out.append(" ".join(f"<{k}:{len(v)}>{v}" for k, v in f if v) + " <EOR>\n")
    return "".join(out)


def write_text(path, text):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="ascii", errors="replace", newline="\r\n") as fh:
        fh.write(text)
    os.replace(tmp, path)


def read_new(tool, have):
    """(first, next, records) of the radio; `have`: seq -> record already read."""
    ser = tool.ser
    for _ in range(50):
        info = tp.log_info(ser)
        if not info["busy"]:
            break
        time.sleep(0.1)
    first, end = info["first"], info["next"]
    rec = {s: r for s, r in have.items() if first <= s < end}
    want = [s for s in range(first, end) if s not in rec]
    done = 0
    while done < len(want):
        s = want[done]
        n = 1
        while n < tp.LOG_MAX and done + n < len(want) and want[done + n] == s + n:
            n += 1
        for r in tp.log_read(ser, s, n):
            if r:
                rec[r.seq] = r
        done += n
        tool._progress(done * 100 // len(want))
    return first, end, rec


class LogPage(QWidget):
    job = Signal(str, int, object)          # name, bytes, function: the window runs it on the link

    def __init__(self, cfg):
        super().__init__()
        self.cfg, self.proto, self.version, self.items = cfg, 0, "", []
        self.rec, self.uid = {}, None
        v = QVBoxLayout(self)
        top = QHBoxLayout()
        v.addLayout(top)

        box = QGroupBox("Station")
        h = QHBoxLayout(box)
        self.call, self.grid = QLineEdit(maxLength=11), QLineEdit(maxLength=4)
        self.call.setFixedWidth(120)
        self.grid.setFixedWidth(60)
        self.call.setPlaceholderText("3W5ABC")
        self.grid.setPlaceholderText("OK30")
        self.grid.setToolTip("Maidenhead locator, 4 characters")
        for name, w in (("Callsign", self.call), ("Grid", self.grid)):
            h.addWidget(QLabel(name))
            h.addWidget(w)
            w.textEdited.connect(lambda t, w=w: self._upper(w, t))
            w.returnPressed.connect(self._station)
        h.addWidget(QPushButton("Save to radio", clicked=self._station))
        top.addWidget(box)

        box = QGroupBox("Clock of the radio")
        h = QHBoxLayout(box)
        self.clock = QLabel("-")
        h.addWidget(self.clock, 1)
        b = QPushButton("Set from this PC", clicked=self._set_clock)
        b.setToolTip("Time, date and time zone.  FT8 needs the time within about 1 s.")
        h.addWidget(b)
        top.addWidget(box, 1)

        row = QHBoxLayout()
        v.addLayout(row)
        row.addWidget(QPushButton("Read from radio", clicked=self.refresh))
        row.addWidget(QPushButton("Save as ADIF…", clicked=self._save))
        row.addWidget(QPushButton("Clear the radio's logbook…", clicked=self._clear))
        self.info = QLabel()
        row.addWidget(self.info, 1)

        self.t = QTableWidget(0, len(COLS))
        self.t.setHorizontalHeaderLabels(COLS)
        self.t.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.t.verticalHeader().hide()
        self.t.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.t.setEditTriggers(QAbstractItemView.NoEditTriggers)
        v.addWidget(self.t, 1)
        self.clear("Not connected")

    # ── called by the window ───────────────────────────────────────────────
    def clear(self, why):
        """No radio, or one without a logbook.  The contacts already read stay."""
        self.proto = 0
        self.clock.setText("-")
        self.clock.setStyleSheet("")
        self._say(why)

    def connected(self, proto, version, items):
        self.proto, self.version, self.items = proto, version, items
        if proto < 4:
            self.clear(NEEDS)

    def on_job(self, name, result, err):
        """True: the job was one of this page and needs no message box."""
        if name not in ("Logbook", "Station", "Radio clock", "Clear logbook"):
            return False
        if err:
            self._say(err, bad=True)
            return name == "Logbook"        # it also runs by itself
        self._show(result)
        return True

    # ── jobs, run by the link thread ───────────────────────────────────────
    def _all(self, tool, note=""):
        """Everything this page shows, read from the radio."""
        uid = tp.diag(tool.ser)["uid"]
        first, end, rec = read_new(tool, self.rec if uid == self.uid else {})
        call, grid = tp.station(tool.ser)
        flags, zone, t = tp.clock(tool.ser)
        return dict(uid=uid, first=first, next=end, rec=rec, call=call, grid=grid,
                    flags=flags, zone=zone, t=t, pc=time.time(), note=note)

    def _ready(self):
        if self.proto < 4:
            self._say(NEEDS if self.info.text() == NEEDS else "Not connected", bad=True)
        return self.proto >= 4

    def refresh(self):
        if self._ready():
            self.job.emit("Logbook", 0, self._all)

    def _station(self):
        call, grid = self.call.text().strip(), self.grid.text().strip()
        bad = ("The callsign is not valid: 3 to 11 letters, digits or /." if call and not call_ok(call)
               else "The grid is not valid: two letters A-R and two digits, like OK30." if grid and not grid_ok(grid)
               else "")
        if bad:
            self._say(bad, bad=True)
        elif self._ready():
            def run(t):
                if tp.station(t.ser, call, grid) is None:
                    raise RuntimeError("the radio did not accept the callsign or the grid")
                return self._all(t, "Callsign and grid saved in the radio")
            self.job.emit("Station", 0, run)

    def _set_clock(self):
        if not self._ready():
            return
        off = datetime.now().astimezone().utcoffset().total_seconds()
        slot = next((i.slot for i in self.items if i.label == "Time Zone"), None)

        def run(t):
            if slot is not None and off % 3600 == 0:    # the radio knows whole hours only
                _, err = tp.menu_set(t.ser, slot, int(off // 3600))
                if err:
                    raise RuntimeError(err)
            tp.clock(t.ser, time.time())
            time.sleep(0.05)                # the RTC adds the fraction of a second a moment later
            return self._all(t, "Clock set")
        self.job.emit("Radio clock", 0, run)

    def _clear(self):
        if not self._ready():
            return
        if QMessageBox.question(
                self, "Logbook", "Clear the logbook in the radio?\n\nIts contacts are first saved as an "
                f"ADIF file in {backup.AUTO_DIR}.") != QMessageBox.Yes:
            return

        def run(t):
            first, end, rec = read_new(t, self.rec if tp.diag(t.ser)["uid"] == self.uid else {})
            if not rec and first == end:
                return self._all(t, "The logbook was empty")
            path = backup.auto_path("log_before_clear").replace(".csdrbak", ".adi")
            write_text(path, adif(self._sorted(rec), self.version, no_date=0))
            if not tp.log_clear(t.ser, end):
                raise RuntimeError("not cleared: a new contact has just been added. Try again")
            r = self._all(t, f"Cleared.  The contacts are in {path}")
            if r["rec"]:
                raise RuntimeError("the radio did not clear the logbook")
            return r
        self.job.emit("Clear logbook", 0, run)

    # ── window side ────────────────────────────────────────────────────────
    @staticmethod
    def _sorted(rec):
        return [rec[s] for s in sorted(rec) if rec[s].kind == 0]

    def _say(self, text, bad=False):
        self.info.setText(text)
        self.info.setToolTip(text)
        self.info.setStyleSheet("color:#f2c14e" if bad else "")

    @staticmethod
    def _upper(w, text):
        p = w.cursorPosition()
        w.setText(text.upper().replace(" ", ""))
        w.setCursorPosition(p)

    def _show(self, r):
        self.uid, self.rec = r["uid"], r["rec"]
        for w, s in ((self.call, r["call"]), (self.grid, r["grid"])):
            w.setText(s)
        if r["flags"] != 3:
            self.clock.setText("The date is not set: contacts are logged without one" if r["flags"] & 1
                               else "Not set")
            self.clock.setStyleSheet("color:#f2c14e")
        else:
            d = r["t"] - r["pc"]
            self.clock.setText(time.strftime("%Y-%m-%d %H:%M:%S UTC", time.gmtime(r["t"]))
                               + f"   UTC{r['zone']:+d} on its screen   "
                               + ("same as this PC" if abs(d) < 0.15 else f"{d:+.1f} s against this PC"
                                  if abs(d) < 1000 else "differs from this PC"))
            self.clock.setStyleSheet("" if abs(d) < 1 else "color:#f2c14e")
        rows = self._sorted(self.rec)
        lost = r["next"] - r["first"] - len(self.rec)
        self._say((r["note"] + ".   " if r["note"] else "") + f"{len(rows)} contacts"
                  + (f", {lost} damaged" if lost else ""))
        self.t.setUpdatesEnabled(False)
        self.t.setRowCount(len(rows))
        for i, q in enumerate(reversed(rows)):
            g = time.gmtime(q.t_on)
            for c, x in enumerate(("no date" if q.t_on < DAY else time.strftime("%Y-%m-%d", g),
                                   time.strftime("%H:%M:%S", g), q.call, q.grid, band(q.hz),
                                   f"{q.hz / 1e6:.6f}", f"{q.sent:+03d}", f"{q.rcvd:+03d}", q.my_call, q.my_grid)):
                it = QTableWidgetItem(x)
                it.setTextAlignment(Qt.AlignCenter)
                self.t.setItem(i, c, it)
        self.t.setUpdatesEnabled(True)

    def _save(self):
        rows = self._sorted(self.rec)
        if not rows:
            self._say("No contacts to save: read them from the radio first", bad=True)
            return
        no_date, n = None, sum(r.t_on < DAY for r in rows)
        if n:
            s, ok = QInputDialog.getText(
                self, "Save as ADIF", f"{n} contacts were made while the radio had no date.\n"
                "Date for them (YYYY-MM-DD, UTC), or empty to leave them out:", text=time.strftime("%Y-%m-%d", time.gmtime()))
            if not ok:
                return
            if s.strip():
                try:
                    no_date = timegm(time.strptime(s.strip(), "%Y-%m-%d")) // DAY
                except ValueError:
                    self._say("That is not a date", bad=True)
                    return
        d = self.cfg.value("adif_dir", "") or QStandardPaths.writableLocation(QStandardPaths.DocumentsLocation)
        me = (rows[-1].my_call or "csdr").replace("/", "-")
        path, _ = QFileDialog.getSaveFileName(
            self, "Save as ADIF", os.path.join(d, f"{me}_{time.strftime('%Y-%m-%d')}.adi"), "ADIF (*.adi)")
        if not path:
            return
        try:
            text = adif(rows, self.version, no_date)
            write_text(path, text)
        except OSError as e:
            QMessageBox.warning(self, "Save as ADIF", str(e))
            return
        self.cfg.setValue("adif_dir", os.path.dirname(path))
        self._say(f"{text.count('<EOR>')} contacts in {path}")
