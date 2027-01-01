"""Channel memories, kept on the PC."""
import json

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (QAbstractItemView, QHBoxLayout, QHeaderView, QPushButton,
                               QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

COLS = ("Name", "kHz", "Mode", "Width Hz")


class MemoryPage(QWidget):
    recall = Signal(int, str, int)          # Hz, mode name, width
    wanted = Signal()                       # "store": the window calls add()

    def __init__(self, cfg, modes):
        super().__init__()
        self.cfg, self.modes, self._quiet = cfg, modes, True
        v = QVBoxLayout(self)
        row = QHBoxLayout()
        v.addLayout(row)
        row.addWidget(QPushButton("Store current frequency", clicked=self.wanted))
        row.addWidget(QPushButton("Tune to selected", clicked=self._go))
        row.addWidget(QPushButton("Delete", clicked=self._delete))
        row.addStretch(1)
        self.t = QTableWidget(0, len(COLS))
        self.t.setHorizontalHeaderLabels(COLS)
        self.t.horizontalHeader().setSectionResizeMode(0, QHeaderView.Stretch)
        self.t.verticalHeader().hide()
        self.t.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.t.setEditTriggers(QAbstractItemView.EditKeyPressed | QAbstractItemView.SelectedClicked)
        self.t.setToolTip("Double-click tunes the radio, F2 edits")
        self.t.cellDoubleClicked.connect(lambda r, _c: self._go())
        v.addWidget(self.t)
        try:
            self.list = [(str(n), int(hz), str(m), int(w)) for n, hz, m, w in json.loads(cfg.value("memories", "[]"))]
        except (ValueError, TypeError):
            self.list = []
        self._fill()
        self.t.itemChanged.connect(self._edited)

    def _fill(self, select=None):
        self._quiet = True
        self.t.setRowCount(len(self.list))
        for r, (name, hz, mode, width) in enumerate(self.list):
            for c, x in enumerate((name, f"{hz / 1000:.3f}", mode, str(width))):
                it = QTableWidgetItem(x)
                if c:
                    it.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                self.t.setItem(r, c, it)
        if select is not None:
            self.t.selectRow(select)
        self._quiet = False

    def _store(self):
        self.cfg.setValue("memories", json.dumps(self.list))

    def add(self, hz, mode, width):
        self.list.append((f"{hz / 1000:.1f} {mode}", hz, mode, width))
        self._store()
        self._fill(len(self.list) - 1)
        self.t.editItem(self.t.item(len(self.list) - 1, 0))

    def _edited(self, it):
        if self._quiet:
            return
        r = it.row()
        name, khz, mode, width = (self.t.item(r, c).text().strip() for c in range(len(COLS)))
        try:
            hz, width, mode = round(float(khz.replace(",", ".")) * 1000), int(width), mode.upper()
            if not 100_000 <= hz <= 30_000_000 or mode not in self.modes or not 50 <= width <= 15000:
                raise ValueError
            self.list[r] = (name, hz, mode, width)
            self._store()
        except ValueError:
            pass                            # back to what it was
        self._fill(r)

    def _row(self):
        s = self.t.selectionModel().selectedRows()
        return s[0].row() if s else None

    def _go(self):
        r = self._row()
        if r is not None:
            _, hz, mode, width = self.list[r]
            self.recall.emit(hz, mode, width)

    def _delete(self):
        r = self._row()
        if r is not None:
            del self.list[r]
            self._store()
            self._fill(min(r, len(self.list) - 1) if self.list else None)
