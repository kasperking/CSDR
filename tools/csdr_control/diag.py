"""Diagnostics page: what the radio measures about itself (FP_CMD_DIAG)."""
import time

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (QApplication, QFileDialog, QGridLayout, QHBoxLayout, QLabel,
                               QPushButton, QVBoxLayout, QWidget)

GOOD, WARN, PLAIN = "#63d08a", "#f2c14e", "#e6e6e6"
CRASH = ("normal start", "watchdog: the program hung for 2 s", "CPU fault", "NMI", "error handler")
PARTS = ("settings flash", "audio codec", "oscillator", "PA current sensor", "audio DMA", "key expander")
PA_STATE = ("normal", "reducing power", "power at minimum", "tripped", "cooling down")
PA_FAULT = ("", "overcurrent", "overtemperature", "high SWR", "current sensor lost")


def _ago(s):
    return f"{s // 3600}:{s // 60 % 60:02d}:{s % 60:02d}"


def rows(d, base):
    """[(name, value, good: True / False / None)] from two DIAG answers."""
    a, us = d["audio"], d["cyc_per_us"]
    ms = lambda c: f"{c / us / 1000:.2f} ms"
    dif = lambda k, i: (d[k][i] - base[k][i]) & 0xFFFFFFFF
    lost = (d["sai_lost"] - base["sai_lost"]) & 0xFFFFFFFF
    ring = lambda v: "not used" if v == 0 else f"{(v - 1) / 192:.1f} ms"
    c = d["crash"]
    return [
        ("Running for", _ago(d["uptime_ms"] // 1000), None),
        ("Radio ID", d["uid"], None),
        ("Last restart", CRASH[c[0]] if c[0] < len(CRASH) else f"code {c[0]}", c[0] == 0),
        *([("  at", f"pc {c[1]:08X}  lr {c[2]:08X}  CFSR {c[3]:08X}  HFSR {c[4]:08X}", None)] if c[0] > 1 else []),
        ("Parts not found", ", ".join(p for i, p in enumerate(PARTS) if d["hw_faults"] >> i & 1) or "none",
         d["hw_faults"] == 0),
        ("PA protection", PA_STATE[d["pa_state"]] + (f", {PA_FAULT[d['pa_fault']]}" if d["pa_fault"] else ""),
         d["pa_state"] == 0),
        ("Stack never used", f"{d['stack_free']} bytes", d["stack_free"] > 2048),
        ("Audio blocks", str(a[0]), None),
        ("Audio blocks lost", str(lost), lost == 0),
        ("Blocks late", str(a[3] + a[4]), a[3] + a[4] == 0),
        ("Longest wait for a block", ms(a[1]), None),
        ("Block done after at most", f"{ms(a[2])} (limit 5.33)", a[2] / us < 5000),
        ("Longest codec gap", ms(a[6]), a[7] == 0),
        ("USB to PC: lowest buffer", ring(a[8]), None),
        ("USB to PC: ran empty", str(dif("usb", 2)), dif("usb", 2) == 0),
        ("USB to PC: overflow", str(dif("usb", 0)), dif("usb", 0) == 0),
        ("PC to radio: lowest buffer", ring(a[9]), None),
        ("PC to radio: ran empty", str(dif("usb", 4)), dif("usb", 4) == 0),
        ("PC to radio: overflow", str(dif("usb", 3)), dif("usb", 3) == 0),
    ]


class DiagPage(QWidget):
    restart = Signal()                  # zero the counters in the radio

    def __init__(self):
        super().__init__()
        v = QVBoxLayout(self)
        row = QHBoxLayout()
        v.addLayout(row)
        self.b_zero = QPushButton("Count again from 0", clicked=self._zero)
        row.addWidget(self.b_zero)
        row.addWidget(QPushButton("Copy report", clicked=lambda: QApplication.clipboard().setText(self.report())))
        row.addWidget(QPushButton("Save report…", clicked=self._save))
        self.note = QLabel()
        self.note.setStyleSheet("color:#a8adb5")
        row.addWidget(self.note)
        row.addStretch(1)
        self.grid = QGridLayout()
        self.grid.setHorizontalSpacing(24)
        v.addLayout(self.grid)
        v.addStretch(1)
        self.cells, self.extra = [], None       # extra(): lines the window adds to the report
        self.clear("Connect to a radio with firmware v1.21 or later")

    def clear(self, text=""):
        self.base, self.shown, self.t0 = None, [], None
        self.note.setText(text)
        self.b_zero.setEnabled(False)
        self._show()

    def _zero(self):
        self.restart.emit()

    def show_diag(self, d):
        if d["zeroed"] or self.base is None or d["uptime_ms"] < self.base["uptime_ms"]:
            self.base, self.t0 = d, time.time()
            self.b_zero.setEnabled(True)
            if d["zeroed"]:             # its audio peaks are still those from before
                return
        self.note.setText(f"Counting for {_ago(int(time.time() - self.t0))}")
        self.shown = rows(d, self.base)
        self._show()

    def _show(self):
        while len(self.cells) < len(self.shown):
            i = len(self.cells)
            pair = QLabel(), QLabel()
            pair[0].setStyleSheet("color:#a8adb5")
            for c, w in enumerate(pair):
                self.grid.addWidget(w, i, c)
            self.grid.setColumnStretch(1, 1)
            self.cells.append(pair)
        for i, (n, t) in enumerate(self.cells):
            name, text, good = self.shown[i] if i < len(self.shown) else ("", "", None)
            n.setText(name)
            t.setText(text)
            t.setStyleSheet("color:" + (PLAIN if good is None else GOOD if good else WARN))

    def report(self):
        lines = [time.strftime("CSDR report %Y-%m-%d %H:%M:%S")] + (self.extra() if self.extra else [])
        lines += [self.note.text()]
        lines += [f"{n:<28}{t}{'' if good in (None, True) else '   <-- check'}" for n, t, good in self.shown]
        return "\n".join(lines) + "\n"

    def _save(self):
        p, _ = QFileDialog.getSaveFileName(self, "Save report", time.strftime("csdr_report_%Y-%m-%d.txt"),
                                           "Text (*.txt)")
        if p:
            with open(p, "w", encoding="utf-8") as f:
                f.write(self.report())
