"""Settings page, built from the menu table the radio sends: a new menu item in
the firmware shows up here without a change to this file."""
import time

from PySide6.QtCore import QEvent, QObject, QTimer, Signal
from PySide6.QtWidgets import (QComboBox, QFormLayout, QGroupBox, QHBoxLayout, QLabel,
                               QPushButton, QScrollArea, QSpinBox, QVBoxLayout, QWidget)

import toolproto as tp

COLUMNS = 4
SETTLE_MS = 300     # the radio saves to flash after a change: send the last value only
HOLD_S = 1.2
USB_ITEM = "USB"    # switching it off would cut the link this page uses


def spin_box(lo, hi, step):
    """A box that reports a typed number once, when it is complete."""
    w = QSpinBox(minimum=lo, maximum=hi, singleStep=step)
    w.setKeyboardTracking(False)
    w.editingFinished.connect(lambda: w.lineEdit().setModified(False))
    return w


def typing(w):
    """A number is half typed here: a value read from the radio must not replace it."""
    return isinstance(w, QSpinBox) and w.hasFocus() and w.lineEdit().isModified()


class NoWheel(QObject):
    """Scrolling the page must not change a setting under the mouse."""

    def eventFilter(self, w, e):
        if e.type() == QEvent.Wheel and not w.hasFocus():
            e.ignore()
            return True
        return False


class SettingsPage(QScrollArea):
    changed = Signal(int, int)      # slot, value

    def __init__(self):
        super().__init__()
        self.setWidgetResizable(True)
        self._guard = NoWheel(self)
        self.items, self.widgets, self._held, self._wait = {}, {}, {}, {}
        self._timer = QTimer(self, singleShot=True, interval=SETTLE_MS)
        self._timer.timeout.connect(self._send)
        self.message("Connect to a radio with firmware v1.19 or later")

    def message(self, text):
        self.items, self.widgets, self._wait = {}, {}, {}
        lab = QLabel(text)
        lab.setMargin(20)
        self.setWidget(lab)

    def build(self, items):
        self.items = {it.slot: it for it in items}
        self.widgets, self._held, self._wait = {}, {}, {}
        page = QWidget()
        cols = QHBoxLayout(page)
        boxes = []
        order = sorted(items, key=lambda i: i.rank)
        for g in order:
            if g.type != tp.T_GROUP:
                continue
            kids = [i for i in order if i.parent == g.slot and i.type not in (tp.T_GROUP, tp.T_ACTION)]
            if kids:
                boxes.append((g, kids))
        layouts, load = [], []
        for _ in range(COLUMNS):
            v = QVBoxLayout()
            cols.addLayout(v, 1)
            layouts.append(v)
            load.append(0)
        for g, kids in boxes:
            box = QGroupBox(g.label)
            form = QFormLayout(box)
            for it in kids:
                form.addRow(it.label, self._widget(it))
            k = load.index(min(load))
            load[k] += len(kids) + 2
            layouts[k].addWidget(box)
        for v in layouts:
            v.addStretch(1)
        self.setWidget(page)

    def _widget(self, it):
        if it.type == tp.T_INFO:
            w = QLabel(it.strings[0] if it.strings else "")
        elif it.type == tp.T_TIME:
            w = QPushButton("--:--:--")
            w.setToolTip("Click to set the radio's clock to the time of this PC")
            w.clicked.connect(lambda: self.changed.emit(it.slot, self._pc_time()))
        elif it.type == tp.T_INT:
            w = spin_box(it.min, it.max, max(1, it.step))
            w.setSuffix(f" {it.suffix}" if it.suffix else "")
            w.valueChanged.connect(lambda v: self._edit(it.slot, v))
        else:
            w = QComboBox()
            w.addItems(it.strings)
            w.currentIndexChanged.connect(lambda v: self._edit(it.slot, v))
        if it.type in (tp.T_INT, tp.T_ENUM, tp.T_BOOL):
            w.installEventFilter(self._guard)
        if it.label == USB_ITEM:
            w.setEnabled(False)
            w.setToolTip("Change this on the radio: off, it cuts the connection")
        self.widgets[it.slot] = w
        return w

    @staticmethod
    def _pc_time():
        t = time.localtime()
        return t.tm_hour * 3600 + t.tm_min * 60 + min(59, t.tm_sec)

    def _edit(self, slot, v):
        self._held[slot] = time.monotonic() + HOLD_S
        self._wait[slot] = v
        self._timer.start()

    def _send(self):
        wait, self._wait = self._wait, {}
        for slot, v in wait.items():
            self._held[slot] = time.monotonic() + HOLD_S
            self.changed.emit(slot, v)

    def release(self, slot):
        """The radio has answered: show its value from now on."""
        if slot not in self._wait:
            self._held.pop(slot, None)

    def limits(self, it):
        """Limits follow the mode (BW) and the PA (RF Power)."""
        w = self.widgets.get(it.slot)
        if w is None or it == self.items.get(it.slot):
            return
        if typing(w):                       # comes again in a second
            return
        self.items[it.slot] = it
        if isinstance(w, QLabel):
            w.setText(it.strings[0] if it.strings else "")
        elif isinstance(w, QSpinBox):
            w.blockSignals(True)
            w.setRange(it.min, it.max)
            w.setSingleStep(max(1, it.step))
            w.setSuffix(f" {it.suffix}" if it.suffix else "")
            w.blockSignals(False)

    def show_values(self, values):
        now = time.monotonic()
        for slot, w in self.widgets.items():
            if slot not in values or self._held.get(slot, 0.0) > now or typing(w):
                continue
            v = values[slot]
            w.blockSignals(True)
            if isinstance(w, QSpinBox):
                # a value the knob cannot reach must not be shown as another one
                w.setRange(min(w.minimum(), v), max(w.maximum(), v))
                w.setValue(v)
            elif isinstance(w, QComboBox):
                w.setCurrentIndex(v)
            elif isinstance(w, QPushButton):
                w.setText(f"{v // 3600:02d}:{v % 3600 // 60:02d}:{v % 60:02d}   set to PC time")
            w.blockSignals(False)
