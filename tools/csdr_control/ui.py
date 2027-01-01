"""CSDR Control main window."""
import hashlib
import os
import sys
import time
from collections import deque

import numpy as np
import pyqtgraph as pg
from PIL import Image
from PySide6.QtCore import QRectF, QSettings, QStandardPaths, Qt, QTimer, QUrl, Signal
from PySide6.QtGui import QColor, QDesktopServices, QFont, QImage, QPainter, QPalette, QPixmap, QTextCursor
from PySide6.QtWidgets import (
    QApplication, QButtonGroup, QCheckBox, QComboBox, QFileDialog, QFormLayout, QGridLayout,
    QGroupBox, QHBoxLayout, QInputDialog, QLabel, QLineEdit, QMainWindow, QMessageBox,
    QPlainTextEdit, QProgressBar, QPushButton, QScrollArea, QSlider, QTabWidget,
    QVBoxLayout, QWidget)

import backup
import flash_tool as ft
import toolproto as tp
from demod import Demod
from diag import DiagPage
from firmware import ServicePage
from link import Link, radio_ports
from logbook import LogPage
from memories import MemoryPage
from recorder import Recorder
from rigserver import PORT as RIG_PORT, RigServer
from settings import NoWheel, SettingsPage, spin_box, typing
from speaker import Speaker, outputs
from stream import RATE, Balance, Capture, spectrum

FMIN, FMAX = 100_000, 30_000_000
AM_LOW_IF = 10_000              # AM_LOW_IF_HZ: in AM the LO sits this far above the dial
CW_PITCH = 700                  # used until the radio reports it (v1.19+)
SL_HZ = (0, 50, 100, 200, 300, 400, 500, 600, 700, 800, 900, 1000)
MODES = [("LSB", 1), ("USB", 2), ("CW", 3), ("AM", 5), ("FM", 4), ("DIGU", 6), ("DIGL", 9)]
LSB, USB, CW, FM, AM, DIGU, DIGL = 1, 2, 3, 4, 5, 6, 9
BANDS = [("160", 1_840_000, 1_800_000, 2_000_000), ("80", 3_700_000, 3_500_000, 4_000_000),
         ("60", 5_357_000, 5_330_000, 5_410_000), ("40", 7_100_000, 7_000_000, 7_300_000),
         ("30", 10_120_000, 10_100_000, 10_150_000), ("20", 14_200_000, 14_000_000, 14_350_000),
         ("17", 18_120_000, 18_068_000, 18_168_000), ("15", 21_250_000, 21_000_000, 21_450_000),
         ("12", 24_940_000, 24_890_000, 24_990_000), ("10", 28_500_000, 28_000_000, 29_700_000)]
STEPS = [1, 10, 100, 500, 1000, 5000, 9000, 10000]
HOLD_S = 0.8                    # a control the user has just moved ignores the radio this long
LAG_S = 0.09                    # a retune reaches the captured samples this much later
WF_ROWS = 300
DEMOD, IQ = 1, 0                # values of XS
_LOCK_HASH = hashlib.sha256(b"111").hexdigest()     # Flash tab, as in the old tool

STYLE = """
* { font-family: 'Segoe UI'; font-size: 10pt; color: #e6e6e6; }
QMainWindow, QWidget { background: #17191c; }
QGroupBox { border: 1px solid #33373d; border-radius: 4px; margin-top: 9px; padding-top: 6px; }
QGroupBox::title { subcontrol-origin: margin; left: 8px; color: #a8adb5; }
QPushButton { background: #2a2e34; border: 1px solid #3c4149; border-radius: 3px; padding: 4px 8px; }
QPushButton:hover { background: #363b43; }
QPushButton:checked { background: #c77700; border-color: #e89a20; color: #ffffff; }
QPushButton#ptt { font-weight: bold; padding: 9px; }
QPushButton#ptt[on="true"] { background: #c0392b; border-color: #ff5a4a; color: #ffffff; }
QPushButton:disabled, QLabel:disabled, QComboBox:disabled { color: #6b7078; }
QLineEdit, QPlainTextEdit { background: #22252a; border: 1px solid #3c4149; border-radius: 3px; padding: 2px 4px; }
QTabBar::tab { background: #22252a; padding: 6px 16px; } QTabBar::tab:selected { background: #363b43; }
QProgressBar { background: #22252a; border: 1px solid #3c4149; border-radius: 3px; text-align: center; }
QProgressBar::chunk { background: #2e8b57; }
QCheckBox::indicator { width: 12px; height: 12px; border: 1px solid #8a8f98; border-radius: 2px; background: #22252a; }
QCheckBox::indicator:checked { background: #c77700; }
"""
TEXT_MAX = 8000             # decoded characters kept


def fmt_freq(hz):
    return f"{hz // 1_000_000}.{hz // 1000 % 1000:03d}.{hz % 1000:03d}"


def s_units(dbm):
    return f"S9+{dbm + 73}" if dbm > -73 else f"S{max(0, min(9, round(9 + (dbm + 73) / 6)))}"


def passband(mode, width, lo_cut, pitch=CW_PITCH, cw_rev=False):
    """Passband edges in Hz relative to the dial."""
    if mode in (LSB, DIGL):
        return -(lo_cut + width), -lo_cut
    if mode == CW:
        c = -pitch if cw_rev else pitch
        return c - width / 2, c + width / 2
    if mode in (AM, FM):
        return -width / 2, width / 2
    return lo_cut, lo_cut + width


class FreqDisplay(QWidget):
    """Large frequency; the wheel over a digit changes that digit."""
    changed = Signal(int)
    DIGITS = 8

    def __init__(self):
        super().__init__()
        self.hz = 14_200_000
        self.tx = False
        self._font = QFont("Consolas", 34, QFont.Bold)
        self.setMinimumSize(330, 58)
        self.setToolTip("Wheel over a digit to change it, double-click to type")

    def show_hz(self, hz, tx=False):
        if (hz, tx) != (self.hz, self.tx):
            self.hz, self.tx = hz, tx
            self.update()

    def _cells(self):
        """(x, width, character, weight) of each character."""
        w, x, out = self.width() / 9.4, 0.0, []
        text = f"{self.hz:0{self.DIGITS}d}"
        for i, c in enumerate(text):
            p = self.DIGITS - 1 - i
            out.append((x, w, c, 10 ** p))
            x += w
            if p in (3, 6):
                out.append((x, w * 0.5, ".", 0))
                x += w * 0.5
        return out

    def paintEvent(self, _):
        p = QPainter(self)
        p.setFont(self._font)
        lead = True
        for x, w, c, weight in self._cells():
            lead = lead and c == "0"
            p.setPen(QColor("#4a4e55" if lead else "#ff5a4a" if self.tx else "#ffffff"))
            p.drawText(QRectF(x, 0, w, self.height()), Qt.AlignCenter, c)

    def wheelEvent(self, e):
        for x, w, _, weight in self._cells():
            if weight and x <= e.position().x() < x + w:
                d = weight if e.angleDelta().y() > 0 else -weight
                self.changed.emit(self.hz + d)
        e.accept()

    def mouseDoubleClickEvent(self, _):
        v, ok = QInputDialog.getDouble(self, "Frequency", "kHz:", self.hz / 1000,
                                       FMIN / 1000, FMAX / 1000, 3)
        if ok:
            self.changed.emit(round(v * 1000))


class FreqAxis(pg.AxisItem):
    absolute = True

    def tickStrings(self, values, scale, spacing):
        if not self.absolute:
            return [f"{v:.0f}" for v in values]
        return [f"{v / 1e6:.{3 if spacing >= 1000 else 4}f}" for v in values]


class TuneView(pg.ViewBox):
    """Click tunes, the wheel steps, a drag near a passband edge sets the width."""
    clicked, stepped = Signal(float), Signal(int)
    edge_drag = Signal(float, bool)         # frequency, finished

    def __init__(self, near_edge):
        super().__init__(enableMenu=False)
        self.setMouseEnabled(False, False)
        self._near, self._drag = near_edge, False

    def mouseClickEvent(self, e):
        if e.button() == Qt.LeftButton:
            self.clicked.emit(self.mapSceneToView(e.scenePos()).x())
            e.accept()

    def wheelEvent(self, e, axis=None):
        self.stepped.emit(1 if e.delta() > 0 else -1)
        e.accept()

    def mouseDragEvent(self, e, axis=None):
        x = self.mapSceneToView(e.scenePos()).x()
        if e.isStart():
            px = self.viewPixelSize()[0]
            self._drag = self._near(self.mapSceneToView(e.buttonDownScenePos()).x(), 8 * px)
        if self._drag:
            self.edge_drag.emit(x, e.isFinish())
        e.accept()


class Scope(QWidget):
    """Spectrum and waterfall on one frequency axis."""

    def __init__(self, near_edge):
        super().__init__()
        self.view_s, self.view_w = TuneView(near_edge), TuneView(near_edge)
        gl = pg.GraphicsLayoutWidget()
        gl.ci.layout.setSpacing(0)
        gl.ci.layout.setContentsMargins(0, 4, 8, 0)
        self.axis = FreqAxis("bottom")
        self.ps = gl.addPlot(row=0, col=0, viewBox=self.view_s, axisItems={"bottom": self.axis})
        self.pw = gl.addPlot(row=1, col=0, viewBox=self.view_w)
        for p in (self.ps, self.pw):
            p.getAxis("left").setWidth(38)
            p.hideButtons()
            for a in ("left", "bottom"):
                p.getAxis(a).setTextPen("#a8adb5")
        self.pw.hideAxis("bottom")
        self.pw.getAxis("left").setTicks([])
        self.pw.setXLink(self.ps)
        self.ps.showGrid(x=True, y=True, alpha=0.18)
        gl.ci.layout.setRowStretchFactor(0, 2)
        gl.ci.layout.setRowStretchFactor(1, 3)
        self.trace = self.ps.plot(pen=pg.mkPen("#f2c14e", width=1))
        self.peak = self.ps.plot(pen=pg.mkPen("#8a8f98", width=1))
        self.img = pg.ImageItem(axisOrder="row-major")
        self.img.setLookupTable(pg.colormap.get("inferno").getLookupTable(nPts=256))
        self.pw.addItem(self.img)
        self.bands, self.lines = [], []
        for p in (self.ps, self.pw):
            b = pg.LinearRegionItem(movable=False, brush=(255, 255, 255, 34), pen=(255, 255, 255, 90))
            m = pg.InfiniteLine(pen=pg.mkPen("#ff5a4a", width=1))
            b.setAcceptedMouseButtons(Qt.NoButton)
            p.addItem(b, ignoreBounds=True)
            p.addItem(m, ignoreBounds=True)
            self.bands.append(b)
            self.lines.append(m)
        self.view_w.invertY(True)
        self.view_w.setYRange(0, WF_ROWS, padding=0)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(gl)
        self.clear()

    def clear(self):
        self.wf = self.avg = self.hold = None
        self.key = self.centre = self.levels = None
        self.trace.clear()
        self.peak.clear()
        self.img.clear()

    def add(self, db, df, centre, first, smooth, peak_hold, rng):
        """One line: bin 0 at `first` Hz from `centre`, bins `df` wide."""
        if self.key != (len(db), df, first):
            self.clear()
            self.key = (len(db), df, first)
            self.wf = np.full((WF_ROWS, len(db)), -160.0, np.float32)
        if self.centre is not None and centre != self.centre:
            self._shift(round((centre - self.centre) / df))
        if self.centre is None or abs(centre - self.centre) >= df / 2:
            self.centre = centre
        self.wf[1:] = self.wf[:-1].copy()
        self.wf[0] = db
        self.avg = db.copy() if self.avg is None else self.avg + (db - self.avg) * (1 - smooth)
        # IQ: the scale starts at the noise floor.  Audio is mostly empty above the
        # filter, so its scale hangs from the strongest part instead.
        top = float(self.avg.max())
        low = float(np.median(self.avg)) - 8 if first < 0 else top + 5 - rng
        if self.levels is None or abs(low - self.levels) > 30:
            self.levels = low
        self.levels += 0.05 * (low - self.levels)
        lo, hi = self.levels, self.levels + rng
        x0 = centre + first
        x = x0 + np.arange(len(db)) * df
        self.trace.setData(x, self.avg)
        if peak_hold:
            self.hold = self.avg.copy() if self.hold is None else np.maximum(self.hold, self.avg)
            self.peak.setData(x, self.hold)
        elif self.hold is not None:
            self.hold = None
            self.peak.clear()
        self.img.setImage(self.wf, autoLevels=False, levels=(lo, hi))
        self.img.setRect(QRectF(x0 - df / 2, 0, len(db) * df, WF_ROWS))
        self.ps.setYRange(lo, max(hi, top + 5), padding=0)

    def _shift(self, k):
        """Retuned by k bins: move the history so signals keep their place."""
        n = self.wf.shape[1]
        self.hold = None
        if abs(k) >= n:
            self.wf[:] = -160.0
            self.avg = None
        elif k:
            self.wf = np.roll(self.wf, -k, 1)
            gap = slice(n - k, n) if k > 0 else slice(0, -k)
            self.wf[:, gap] = -160.0
            if self.avg is not None:
                self.avg = np.roll(self.avg, -k)
                self.avg[gap] = np.median(self.avg)

    def mark(self, dial, band):
        for b, m in zip(self.bands, self.lines):
            b.setRegion(band)
            m.setPos(dial)


class Window(QMainWindow):
    def __init__(self, link=None, capture=None, settings=None):
        super().__init__()
        self.setWindowTitle("CSDR Control")
        self.cfg = settings or QSettings("CSDR", "CSDR Control")
        self.link, self.cap = link or Link(), capture or Capture()
        self.r = {}                     # radio state as last reported
        self.held = {}                  # control -> time until which the user owns it
        self.centres = deque([(0.0, 14_200_000)], maxlen=200)
        self.balance = Balance()
        self.rec = Recorder()
        self.spk, self.demod = Speaker(), Demod()
        self.raw = {}                   # as the radio reports, without the user's pending changes
        self.spk_retry, self.spk_rescan, self.spk_err = 0.0, True, ""
        self.cap.sink = self._audio
        self.was_connected = False      # before a firmware update
        self.online, self.cap_retry, self.digi, self.cap_err = False, 0.0, None, ""
        self._build()
        self.link.state.connect(self._on_state)
        self.link.status.connect(self._on_status)
        self.link.progress.connect(self.bar.setValue)
        self.link.job_done.connect(self._on_job)
        self.link.menu.connect(self._on_menu)
        self.link.menu_item.connect(self.page_set.limits)
        self.link.menu_values.connect(self.page_set.show_values)
        self.link.menu_reply.connect(self._on_menu_reply)
        self.link.ptt.connect(self._on_ptt)
        self.link.diag.connect(self._on_diag)
        self.link.text.connect(self._on_text)
        self.rig = RigServer(self.link)
        self.rig.changed.connect(self._rig_state)
        self.rig_on.setChecked(self.cfg.value("rig_server", "0") == "1")
        self._ports()
        self._on_status("off", "Not connected")
        self.timer = QTimer(self, interval=45)
        self.timer.timeout.connect(self._tick)
        self.timer.start()
        if self.port.count() and self.port.currentData()[1]:
            self.btn_conn.setChecked(True)

    # ── layout ─────────────────────────────────────────────────────────────
    def _build(self):
        self._no_wheel = NoWheel(self)
        self.tabs = QTabWidget()
        self.setCentralWidget(self.tabs)
        self.tabs.addTab(self._radio_tab(), "Radio")
        self.page_set = SettingsPage()
        self.page_set.changed.connect(self.link.set_menu)
        self.tabs.addTab(self.page_set, "Settings")
        self.page_mem = MemoryPage(self.cfg, dict(MODES))
        self.page_mem.wanted.connect(self._mem_store)
        self.page_mem.recall.connect(self._mem_recall)
        self.tabs.addTab(self.page_mem, "Memories")
        self.page_log = LogPage(self.cfg)
        self.page_log.job.connect(self._job)
        self.tabs.addTab(self.page_log, "Logbook")
        self.tabs.addTab(self._logo_tab(), "Boot logo")
        self.page_srv = ServicePage(self.cfg)
        self.page_srv.may_update = self._may_update
        self.page_srv.make_backup.connect(self._backup)
        self.page_srv.restore.connect(self._restore)
        self.page_srv.updating.connect(self._updating)
        self.tabs.addTab(self.page_srv, "Backup, firmware")
        self.page_diag = DiagPage()
        self.page_diag.restart.connect(lambda: setattr(self.link, "zero_diag", True))
        self.page_diag.extra = self._report_head
        self.tabs.addTab(self.page_diag, "Diagnostics")
        self.tabs.currentChanged.connect(self._tab_changed)
        self.tab_flash = self._flash_tab()
        corner = QPushButton("Flash…", clicked=self._unlock_flash)
        self.tabs.setCornerWidget(corner)
        self.bar = QProgressBar()
        self.bar.setMaximumWidth(220)
        self.bar.hide()
        self.lbl_status, self.lbl_cap = QLabel(), QLabel()
        sb = self.statusBar()
        sb.addWidget(self.lbl_status)
        sb.addWidget(self.lbl_cap)
        sb.addPermanentWidget(self.bar)
        room = self.screen().availableSize()
        self.resize(min(1300, room.width()), min(920, room.height() - 40))

    def _radio_tab(self):
        page = QWidget()
        root = QHBoxLayout(page)
        left, right = QVBoxLayout(), QVBoxLayout()
        root.addLayout(left, 1)
        side = QWidget()                # scrolls on a low screen
        side.setLayout(right)
        right.setContentsMargins(0, 0, 0, 0)
        area = QScrollArea(widgetResizable=True, frameShape=QScrollArea.NoFrame)
        area.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        area.setWidget(side)
        area.setFixedWidth(252 + area.verticalScrollBar().sizeHint().width())
        root.addWidget(area)

        # connection, frequency, meter
        top = QHBoxLayout()
        left.addLayout(top)
        self.freq = FreqDisplay()
        self.freq.changed.connect(self.tune)
        top.addWidget(self.freq)
        v = QVBoxLayout()
        top.addLayout(v)
        self.meter = QProgressBar(minimum=-127, maximum=-13)
        self.meter.setFixedWidth(230)
        self.lbl_vfo = QLabel("VFO A")
        self.lbl_vfo.setStyleSheet("color:#a8adb5")
        v.addWidget(self.meter)
        v.addWidget(self.lbl_vfo)
        top.addStretch(1)
        self.port = QComboBox()
        self.port.setMinimumWidth(190)
        self.btn_conn = QPushButton("Connect", checkable=True)
        self.btn_conn.toggled.connect(self._connect)
        top.addWidget(self.port)
        top.addWidget(QPushButton("Refresh", clicked=self._ports))
        top.addWidget(self.btn_conn)

        row = QHBoxLayout()
        left.addLayout(row)
        self.bands = QButtonGroup(self)
        for i, (name, *_r) in enumerate(BANDS):
            b = QPushButton(name, checkable=True)
            b.setMaximumWidth(44)
            self.bands.addButton(b, i)
            row.addWidget(b)
        self.bands.idClicked.connect(self._band)
        row.addSpacing(14)
        self.modes = QButtonGroup(self)
        for name, code in MODES:
            b = QPushButton(name, checkable=True)
            self.modes.addButton(b, code)
            row.addWidget(b)
        self.modes.idClicked.connect(self._mode)
        row.addStretch(1)
        row.addWidget(QLabel("Step"))
        self.step = QComboBox()
        for s in STEPS:
            self.step.addItem(f"{s} Hz" if s < 1000 else f"{s // 1000} kHz", s)
        self.step.setCurrentIndex(int(self.cfg.value("step", 2)))
        row.addWidget(self.step)

        # stream and display
        row = QHBoxLayout()
        left.addLayout(row)
        row.addWidget(QLabel("USB audio"))
        self.streams = QButtonGroup(self)
        for name, code, tip in (
                ("Demod", DEMOD, "The PC hears the receiver audio (WSJT-X, recording)"),
                ("IQ", IQ, "±24 kHz around the LO for the spectrum; other programs get I/Q, not audio")):
            b = QPushButton(name, checkable=True)
            b.setToolTip(tip)
            self.streams.addButton(b, code)
            row.addWidget(b)
        self.streams.idClicked.connect(self._stream)
        row.addSpacing(14)
        self.span = QComboBox()
        self.span.setMinimumWidth(104)
        self.span.currentIndexChanged.connect(self._view)
        row.addWidget(QLabel("Span"))
        row.addWidget(self.span)
        self.fft = QComboBox()
        for n in (1024, 2048, 4096, 8192, 16384, 32768):
            self.fft.addItem(f"{n}", n)
        self.fft.setCurrentIndex(int(self.cfg.value("fft", 3)))
        row.addWidget(QLabel("FFT"))
        row.addWidget(self.fft)
        self.smooth = self._slider(0, 95, int(self.cfg.value("smooth", 60)))
        self.range = self._slider(30, 120, int(self.cfg.value("range", 70)))
        for name, w in (("Smooth", self.smooth), ("Range", self.range)):
            row.addWidget(QLabel(name))
            row.addWidget(w)
        self.peak = QCheckBox("Peak hold")
        self.image_fix = QCheckBox("Image fix", checked=True)
        self.image_fix.setToolTip("Correct the mixer's gain and phase error in the IQ spectrum")
        row.addWidget(self.peak)
        row.addWidget(self.image_fix)
        row.addStretch(1)
        self.btn_rec = QPushButton("Record", checkable=True)
        self.btn_rec.setToolTip("Writes the USB audio (sound or I/Q) to a WAV file")
        self.btn_rec.clicked.connect(self._record)
        row.addWidget(self.btn_rec)
        row.addWidget(QPushButton("Folder", clicked=self._rec_open))

        self.scope = Scope(self._near_edge)
        for vb in (self.scope.view_s, self.scope.view_w):
            vb.clicked.connect(self._click)
            vb.stepped.connect(self._wheel)
            vb.edge_drag.connect(self._edge)
        left.addWidget(self.scope, 1)
        self.lbl_note = QLabel()
        self.lbl_note.setStyleSheet("color:#f2c14e")
        left.addWidget(self.lbl_note)
        self.decoded = QPlainTextEdit(readOnly=True, maximumBlockCount=500)
        self.decoded.setFixedHeight(76)
        self.decoded.hide()
        left.addWidget(self.decoded)

        # receiver
        box = QGroupBox("Receiver")
        f = QFormLayout(box)
        self.vol = self._ctl("ag", self._slider(0, 100, 50), lambda v: f"AG0{round(v * 2.55):03d};", "AG0;")
        self.sql = self._ctl("sq", self._slider(0, 100, 0), lambda v: f"SQ0{round(v * 2.55):03d};", "SQ0;")
        self.bw = self._ctl("fw", self._spin(50, 15000, 100), lambda v: f"FW{min(v, 9999):04d};", "FW;")
        self.lo = self._ctl("sl", self._combo([f"{h} Hz" for h in SL_HZ]), lambda v: f"SL{v:02d};", "SL;")
        self.shift = self._ctl("shift", self._spin(-2000, 2000, 50), lambda v: f"IS0{v:+05d};", "IS;")
        self.att = self._ctl("ra", self._combo(["0 dB", "6 dB", "12 dB", "18 dB"]), lambda v: f"RA{v:02d};", "RA;")
        self.rfagc = self._ctl("xa", self._combo(["Off", "On"]), lambda v: f"XA{v};", "XA;")
        self.nr = self._ctl("nr", self._combo(["Off", "NR1", "NR2"]), lambda v: f"NR{v};", "NR;")
        self.nrl = self._ctl("rl", self._slider(0, 9, 5), lambda v: f"RL{v:02d};", "RL;")
        self.nb = self._ctl("nb", self._combo(["Off", "On"]), lambda v: f"NB{v};", "NB;")
        self.bc = self._ctl("bc", self._combo(["Off", "BC1", "BC2"]), lambda v: f"BC{v};", "BC;")
        self.btn_spk = QPushButton("PC speaker", checkable=True, checked=self.cfg.value("speaker", "0") == "1")
        self.btn_spk.setToolTip("Play the receiver on this PC.  With IQ this program demodulates: "
                                "the radio's NR, NB, notch, beat cancel and tone do not act on it")
        self.btn_spk.toggled.connect(self._spk_toggle)
        self.spk_vol = self._slider(0, 100, int(self.cfg.value("speaker_vol", 50)))
        self.spk_vol.installEventFilter(self._no_wheel)
        self.spk_vol.valueChanged.connect(self._spk_gain)
        self._spk_gain()
        self.spk_dev = QComboBox()
        self.spk_dev.installEventFilter(self._no_wheel)
        self.spk_dev.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self._spk_list()
        self.spk_dev.activated.connect(self._spk_choose)
        f.addRow("Volume", self.vol)
        f.addRow(self.btn_spk, self.spk_vol)
        f.addRow("Play on", self.spk_dev)
        for name, w in (("Squelch", self.sql), ("Width Hz", self.bw),
                        ("Low cut", self.lo), ("IF shift", self.shift), ("ATT", self.att),
                        ("RF AGC", self.rfagc), ("NR", self.nr), ("NR level", self.nrl),
                        ("NB", self.nb), ("Beat cancel", self.bc)):
            f.addRow(name, w)
        right.addWidget(box)

        box = QGroupBox("VFO")
        g = QGridLayout(box)
        self.vfos = QButtonGroup(self)
        for i, name in enumerate("AB"):
            b = QPushButton(f"VFO {name}", checkable=True)
            self.vfos.addButton(b, i)
            g.addWidget(b, 0, i)
        self.vfos.idClicked.connect(lambda i: self._set("vfo", f"VS{i};", "IF;"))
        self.split = QPushButton("Split", checkable=True)
        self.split.clicked.connect(lambda on: self._set("split", f"SP{int(on)};", "IF;"))
        g.addWidget(self.split, 1, 0)
        g.addWidget(QPushButton("Copy to other", clicked=self._copy_vfo), 1, 1)
        self.rit_on = QPushButton("RIT", checkable=True)
        self.rit_on.clicked.connect(lambda on: self._set("rit_on", f"RT{int(on)};", "IF;"))
        self.rit = self._ctl("rit", self._spin(-9999, 9999, 10),
                             lambda v: f"RC;{'RU' if v >= 0 else 'RD'}{abs(v):05d};", "IF;")
        g.addWidget(self.rit_on, 2, 0)
        g.addWidget(self.rit, 2, 1)
        right.addWidget(box)

        box = QGroupBox("Transmitter")
        f = QFormLayout(box)
        self.pwr = self._ctl("pc", self._slider(5, 100, 100), lambda v: f"PC{v:03d};", "PC;")
        f.addRow("RF power", self.pwr)
        self.lbl_tx = QLabel("-")
        self.lbl_tx.setStyleSheet("color:#a8adb5")
        f.addRow(self.lbl_tx)
        self.tx_limit = QComboBox()
        for m in (1, 3, 5, 10, 30):
            self.tx_limit.addItem(f"{m} min", m * 60)
        self.tx_limit.setToolTip("An over keyed through this program ends after this time")
        self.tx_limit.installEventFilter(self._no_wheel)
        self.tx_limit.currentIndexChanged.connect(
            lambda _: setattr(self.link, "tx_limit", self.tx_limit.currentData()))
        self.tx_limit.setCurrentIndex(int(self.cfg.value("tx_limit", 1)))
        f.addRow("TX limit", self.tx_limit)
        self.btn_ptt = QPushButton(self.PTT_TEXT, objectName="ptt", enabled=False)
        self.btn_ptt.setToolTip("Transmits while held.  The sound is the radio's Mic In setting: "
                                "its microphone, or what the PC plays into the radio")
        self.btn_ptt.pressed.connect(self._ptt_down)
        self.btn_ptt.released.connect(lambda: self.link.gui_ptt(False))
        f.addRow(self.btn_ptt)
        self.keyed = None               # None, "window" or "program"
        right.addWidget(box)
        self.panels = [right.itemAt(i).widget() for i in range(3)]

        box = QGroupBox("Other programs")
        v = QVBoxLayout(box)
        self.rig_on = QCheckBox(f"Hamlib server, port {RIG_PORT}")
        self.rig_on.setToolTip("WSJT-X: rig \"Hamlib NET rigctl\", network server "
                               f"127.0.0.1:{RIG_PORT}, PTT method CAT")
        self.rig_on.toggled.connect(self._rig_toggle)
        self.lbl_rig = QLabel(" ")
        self.lbl_rig.setStyleSheet("color:#a8adb5")
        self.lbl_rig.setWordWrap(True)
        v.addWidget(self.rig_on)
        v.addWidget(self.lbl_rig)
        right.addWidget(box)
        right.addStretch(1)
        for p in (*self.panels, box):
            p.setFixedWidth(250)
        return page

    def _slider(self, lo, hi, v):
        s = QSlider(Qt.Horizontal, minimum=lo, maximum=hi, value=v)
        s.setMinimumWidth(90)
        s.setToolTip(str(v))
        s.valueChanged.connect(lambda x: s.setToolTip(str(x)))
        return s

    def _spin(self, lo, hi, step):
        return spin_box(lo, hi, step)

    def _combo(self, items):
        c = QComboBox()
        c.addItems(items)
        return c

    def _ctl(self, key, w, cmd, check):
        """Bind a control to a radio setting, both ways."""
        w.installEventFilter(self._no_wheel)
        sig = w.currentIndexChanged if isinstance(w, QComboBox) else w.valueChanged
        sig.connect(lambda v: self._set(key, cmd(v), check))
        w.setProperty("key", key)
        return w

    # ── transmit, other programs ───────────────────────────────────────────
    PTT_TEXT = "PTT (hold)"

    def _ptt_down(self):
        if self.keyed == "program":
            self.link.stop_tx()
        else:
            self.link.gui_ptt(True)

    def _on_ptt(self, on, mine, why):
        self.keyed = ("window" if mine else "program") if on else None
        self.btn_ptt.setText("TRANSMITTING" if self.keyed == "window"
                             else "STOP (another program transmits)" if on else self.PTT_TEXT)
        self.btn_ptt.setProperty("on", on)
        self.btn_ptt.style().polish(self.btn_ptt)
        if why:
            self.statusBar().showMessage(f"TX: {why}", 8000)

    def _rig_toggle(self, on):
        self.cfg.setValue("rig_server", "1" if on else "0")
        if not on:
            self.rig.stop()
        else:
            try:
                self.rig.start()
            except OSError:
                self.rig_on.setChecked(False)
                self.lbl_rig.setText(f"Port {RIG_PORT} is in use (is rigctld running?)")
                return
        self._rig_state()

    def _rig_state(self, *_):
        n = len(self.rig.clients)
        if not self.rig.sock:
            t = " "
        elif not n:
            t = "No program connected"
        else:
            t = f"{n} program{'s' if n > 1 else ''} connected"
            if self.r.get("xs") == IQ:
                t += "\nThey get I/Q now, not sound: choose Demod"
        if t != self.lbl_rig.text():
            self.lbl_rig.setText(t)

    # ── PC loudspeaker ─────────────────────────────────────────────────────
    def _audio(self, data):
        """From the capture thread."""
        self.rec.feed(data)
        if self.r.get("xs") != IQ:
            self.spk.feed(data)
        elif self.spk.mute:
            self.demod.reset()
        elif self.spk.wanted:
            self.spk.feed(self.demod.process(data)[:, None])

    def _demod_set(self):
        """Dial, LO and width of one and the same report: the window may be ahead of the radio."""
        q = self.raw
        if q.get("xs") != IQ or "freq" not in q:
            return
        mode = q.get("mode", USB)
        lo = q.get("lo") or q["freq"] + (AM_LOW_IF if mode == AM else 0)
        a, b = passband(mode, q.get("fw", 3000), q.get("sl_hz", SL_HZ[min(q.get("sl", 0), 11)]),
                        q.get("pitch", CW_PITCH), q.get("cw_rev", False))
        shift = q.get("shift", 0)
        self.demod.set(mode, q["freq"] + (q.get("rit", 0) if q.get("rit_on") else 0) - lo,
                       a + shift, b + shift, LAG_S)
        self.demod.squelch = q.get("sq", 0)

    def _spk_gain(self, *_):
        self.spk.gain = (self.spk_vol.value() / 50) ** 2        # middle: as received, end: +12 dB

    def _spk_list(self):
        """Fill the list as PortAudio knows it now; the user's choice stays."""
        want = self.cfg.value("speaker_dev", "")
        self.spk_dev.clear()
        for i, name in outputs():
            self.spk_dev.addItem(name, i)
            self.spk_dev.setItemData(self.spk_dev.count() - 1, name, Qt.ToolTipRole)
        self.spk_dev.setCurrentIndex(max(0, self.spk_dev.findText(want)))

    def _spk_choose(self, *_):
        self.cfg.setValue("speaker_dev", self.spk_dev.currentText())
        self._spk_toggle(self.btn_spk.isChecked())

    def _spk_toggle(self, on):
        self.cfg.setValue("speaker", "1" if on else "0")
        self.spk.stop()
        self.spk_retry, self.spk_rescan, self.spk_err = 0.0, True, ""

    def _spk_tick(self, now):
        """Keep the loudspeaker running while it is wanted."""
        self.spk.mute = "xs" not in self.r or bool(self.r.get("tx"))
        self.demod.iq_fix = self.balance.fix
        if not (self.btn_spk.isChecked() and self.online and self.cap.active):
            if self.spk.active:
                self.spk.stop()
            return
        if self.spk.active or now < self.spk_retry:
            return
        self.spk_retry = now + 3.0
        try:
            if self.spk_dev.currentData() is None:
                raise RuntimeError("no output device")
            self.spk.start(self.spk_dev.currentData())
            self.spk_err, self.spk_rescan = "", True
        except Exception as e:          # PortAudio: unplugged, or in exclusive use
            self.spk_err = f"PC speaker: {e}"
            if self.spk_rescan and not self.btn_rec.isChecked():
                self.spk_rescan = False         # once: look for devices again
                self.cap.stop()
                self.cap_retry = self.spk_retry = 0.0

    # ── memories, recording, decoded text ──────────────────────────────────
    def _tab_changed(self, *_):
        w = self.tabs.currentWidget()
        self.link.watch_menu, self.link.watch_diag = w is self.page_set, w is self.page_diag
        if w is self.page_log and self.online and not self.r.get("tx") and self.page_log.proto >= 4:
            self.page_log.refresh()

    def _mem_store(self):
        if "freq" in self.r:
            b = self.modes.checkedButton()
            self.page_mem.add(self.r["freq"], b.text() if b else "USB", self.r.get("fw", 3000))

    def _mem_recall(self, hz, mode, width):
        if not self.online or self.r.get("tx"):
            return
        code = dict(MODES)[mode]
        self.modes.button(code).setChecked(True)
        self._mode(code)
        self._set("fw", f"FW{min(width, 9999):04d};", "FW;")    # after the mode, which sets its own
        self.tune(hz)

    def _rec_dir(self):
        d = QStandardPaths.writableLocation(QStandardPaths.MusicLocation) or os.path.expanduser("~")
        return os.path.join(d, "CSDR")

    def _rec_open(self):
        os.makedirs(self._rec_dir(), exist_ok=True)
        QDesktopServices.openUrl(QUrl.fromLocalFile(self._rec_dir()))

    def _record(self, on):
        if not on:
            self.btn_rec.setChecked(True)       # _rec_stop() looks at it
            self._rec_stop()
            return
        if not (self.online and self.cap.active and "xs" in self.r):
            self.btn_rec.setChecked(False)
            self.statusBar().showMessage("No USB audio to record", 5000)
            return
        iq = self.r["xs"] == IQ
        b = self.modes.checkedButton()
        hz = self.centres[-1][1] if iq else self.r["freq"]      # I/Q: what matters is the LO
        try:
            self.rec.start(self._rec_dir(), f"{hz / 1000:.3f}".rstrip("0").rstrip("."),
                           "IQ" if iq else b.text() if b else "audio", iq)
        except OSError as e:
            self.btn_rec.setChecked(False)
            QMessageBox.warning(self, "Record", str(e))

    def _rec_stop(self, why=""):
        if self.btn_rec.isChecked():
            self.rec.stop()
            self.btn_rec.setChecked(False)
            self.btn_rec.setText("Record")
            why = self.rec.error or why
            self.statusBar().showMessage((f"Recording ended, {why}: " if why else "Recorded: ") + self.rec.path, 15000)

    def _on_text(self, source, new):
        self.decoded.setVisible(source != 0)
        self.decoded.setToolTip({1: "CW decoder", 2: "RTTY decoder"}.get(source, ""))
        if new:
            bar = self.decoded.verticalScrollBar()
            end = bar.value() == bar.maximum()
            c = QTextCursor(self.decoded.document())    # the user's selection stays
            c.movePosition(QTextCursor.End)
            c.insertText(new)
            n = self.decoded.document().characterCount() - TEXT_MAX
            if n > 0:                                   # CW has no line breaks: one endless block
                c.movePosition(QTextCursor.Start)
                c.setPosition(n + TEXT_MAX // 4, QTextCursor.KeepAnchor)
                c.removeSelectedText()
            if end:
                bar.setValue(bar.maximum())

    # ── diagnostics, backup, firmware ──────────────────────────────────────
    def _on_diag(self, d):
        self.page_srv.uid = d["uid"]
        self.page_diag.show_diag(d)

    def _report_head(self):
        r = self.r
        return [self.lbl_status.text(),
                f"{r.get('freq', 0)} Hz, CAT mode {r.get('mode', '-')}, USB audio {'IQ' if r.get('xs') == IQ else 'Demod'}",
                self.lbl_tx.text().replace("\n", "   "), f"Capture losses on the PC: {self.cap.lost}",
                f"PC speaker ran empty: {self.spk.ran_empty}, overflow: {self.spk.overflow}, late: {self.spk.late}"]

    def _meta(self, tool):
        m = dict(version=self.link.version)
        if self.link.proto >= 3:
            m["uid"] = tp.diag(tool.ser)["uid"]
        return m

    def _backup(self, path):
        names = tuple(backup.AREAS)

        def run(t):
            backup.save(path, backup.read_areas(t, names), self._meta(t))
            return path
        self._job("Backup", backup.size(names), run)

    def _restore(self, data):
        def run(t):
            keep = backup.auto_path("before_restore")
            backup.save(keep, backup.read_areas(t, data), self._meta(t))
            return backup.write_areas(t, data) + f" (the old contents: {keep})"
        # read the old, compare, erase, write, verify
        self._job("Restore", 5 * sum(len(b) for b in data.values()), run)

    def _may_update(self):
        if self.r.get("tx") and self.online:
            return "Not while transmitting"
        return "Wait for the flash operation to finish" if self.bar.isVisible() else ""

    def _updating(self, on):
        if on:
            self.was_connected = self.btn_conn.isChecked()
            self.btn_conn.setChecked(False)
        self.btn_conn.setEnabled(not on)
        if not on and self.was_connected:
            self._reconnect(8)

    def _reconnect(self, tries):
        """Windows needs some seconds to find the restarted radio."""
        if self.btn_conn.isChecked():
            return
        self._ports()
        self.port.setCurrentIndex(0)            # radios come first
        if self.port.count() and self.port.currentData()[1]:
            self.btn_conn.setChecked(True)
        elif tries:
            QTimer.singleShot(2000, lambda: self._reconnect(tries - 1))

    # ── user → radio ───────────────────────────────────────────────────────
    def _set(self, key, cmd, check):
        if not self.online:
            return
        self.held[key] = time.monotonic() + HOLD_S
        self.link.set(key, cmd, check)

    def _mine(self, key):
        return self.held.get(key, 0.0) > time.monotonic()

    def tune(self, hz):
        if not self.online or self.r.get("tx"):
            return
        hz = int(max(FMIN, min(FMAX, hz)))
        vfo = "FB" if self.r.get("vfo") == 1 else "FA"
        self._set("freq", f"{vfo}{hz:011d};", "IF;")
        self._new_freq(hz)

    def _new_freq(self, hz):
        self.r["freq"] = hz
        self._centre()
        self.freq.show_hz(hz, self.r.get("tx", False))
        for i, (_n, _d, lo, hi) in enumerate(BANDS):
            if lo <= hz <= hi:
                self.bands.button(i).setChecked(True)
                self.cfg.setValue(f"band{i}", hz)
                break
        else:
            self._uncheck(self.bands)
        self._marks()

    def _uncheck(self, group):
        group.setExclusive(False)
        for b in group.buttons():
            b.setChecked(False)
        group.setExclusive(True)

    def _centre(self):
        c = self.r.get("lo") or (       # CAT alone cannot tell the LO in Track mode
            self.r.get("freq", 14_200_000) + (AM_LOW_IF if self.r.get("mode") == AM else 0))
        if c != self.centres[-1][1]:
            self.centres.append((time.monotonic(), c))

    def _band(self, i):
        self.tune(int(self.cfg.value(f"band{i}", BANDS[i][1])))

    def _mode(self, code):
        self.digi = code if code in (DIGU, DIGL) else None
        self._set("mode", f"MD{code};", "MD;")
        # CAT reports DIGU and DIGL as USB and LSB
        self.r["mode"] = code if "lo" in self.r else {DIGU: USB, DIGL: LSB}.get(code, code)
        self._centre()
        self._marks()

    def _stream(self, code):
        self._set("xs", f"XS{code};", "XS;")
        self.r["xs"] = code
        self._stream_changed()

    def _stream_changed(self):
        self._rec_stop("the USB audio changed")
        iq = self.r.get("xs") == IQ
        self.streams.button(IQ if iq else DEMOD).setChecked(True)
        self.cap.flush(skip=RATE // 5)          # samples of the old kind still on the way
        self.spk.hold(0.25)
        self.demod.reset()
        self.balance.reset()
        self.scope.clear()
        self.scope.axis.absolute = iq
        self.image_fix.setEnabled(iq)
        self.span.blockSignals(True)
        self.span.clear()
        for s in (48000, 24000, 12000, 6000, 3000) if iq else (3000, 5000, 10000, 24000):
            self.span.addItem(f"±{s // 2000}.{s // 200 % 10} kHz" if iq else f"{s // 1000} kHz", s)
        self.span.setCurrentIndex(int(self.cfg.value("span_iq" if iq else "span_demod", 0 if iq else 1)))
        self.span.blockSignals(False)
        self.scope.axis.picture = None
        self._view()
        self._marks()
        self._rig_state()

    def _copy_vfo(self):
        if "freq" in self.r:
            other = "FA" if self.r.get("vfo") == 1 else "FB"
            self._set("copy", f"{other}{self.r['freq']:011d};", f"{other};")

    def _click(self, x):
        if self.r.get("xs") != IQ:
            return
        st = self.step.currentData()
        if self.r.get("mode") == CW:            # put the clicked carrier on the pitch
            x -= -self._pitch() if self.r.get("cw_rev") else self._pitch()
        self.tune(round(x / st) * st)

    def _pitch(self):
        return self.r.get("pitch", CW_PITCH)

    def _lo_cut(self):
        return self.r.get("sl_hz", SL_HZ[min(self.r.get("sl", 0), 11)])

    def _wheel(self, d):
        st = self.step.currentData()
        f = self.r.get("freq", 0)
        self.tune((f // st + d) * st if d > 0 or f % st == 0 else f // st * st)

    def _near_edge(self, x, tol):
        if self.r.get("xs") != IQ:
            return False
        a, b = self._band_hz()
        return min(abs(x - a), abs(x - b)) < tol

    def _edge(self, x, _finish):
        d, m = abs(x - self._dial()), self.r.get("mode")
        w = (2 * abs(d - self._pitch()) if m == CW else 2 * d if m in (AM, FM) else d - self._lo_cut())
        self.bw.setValue(int(round(w / 50) * 50))

    # ── radio → window ─────────────────────────────────────────────────────
    def _on_state(self, new):
        r, old_xs, old_tx = self.r, self.r.get("xs"), self.r.get("tx")
        old_tune = r.get("freq"), r.get("mode"), self.freq.hz
        new = dict(new)
        self.raw.update(new)
        self._demod_set()
        for k, hold in (("freq", "freq"), ("mode", "mode"), ("xs", "xs")):
            if self._mine(hold):
                new.pop(k, None)
        if "mode" in new and new["mode"] != r.get("mode"):
            self.digi = None
        r.update(new)
        for w in (self.vol, self.sql, self.bw, self.lo, self.shift, self.att, self.rfagc,
                  self.nr, self.nrl, self.nb, self.bc, self.rit, self.pwr):
            k = w.property("key")
            if k in new and not self._mine(k) and not typing(w):
                w.blockSignals(True)
                w.setCurrentIndex(new[k]) if isinstance(w, QComboBox) else w.setValue(new[k])
                w.blockSignals(False)
        if "freq" in r and (r["freq"], r.get("mode"), r["freq"]) != old_tune:
            self._new_freq(r["freq"])
        self._centre()
        if "mode" in new:
            b = self.modes.button(self.digi or r["mode"])
            b.setChecked(True) if b else self._uncheck(self.modes)
        if r.get("tx") != old_tx:
            self.freq.show_hz(r["freq"], r["tx"])
            if not r["tx"]:
                self.cap.flush(skip=RATE // 5)
        if "vfo" in new:
            self.vfos.button(1 if r["vfo"] else 0).setChecked(True)
            self.split.setChecked(r["split"])
            self.rit_on.setChecked(r["rit_on"])
        if "dbm" in new:
            self.meter.setValue(max(-127, min(-13, r["dbm"])))
            self.meter.setFormat("TX" if r.get("tx") else f"{s_units(r['dbm'])}   {r['dbm']} dBm"
                                 + ("   OVERLOAD" if r.get("ovl") else ""))
        if "supply_mv" in new:
            tx = (f"{r['fwd_mw'] / 1000:.1f} W   SWR {r['swr_x100'] / 100:.2f}   ALC {r['alc']}%\n"
                  if r["tx"] else "")
            none = -32768
            self.lbl_tx.setText(
                tx + f"Supply {r['supply_mv'] / 1000:.1f} V"
                + ("" if r["mcu_temp"] == none else f"   MCU {r['mcu_temp']} °C")
                + ("" if r["pa_temp_c10"] == none else f"\nPA sensor {r['pa_temp_c10'] / 10:.0f} °C")
                + f"   CPU {r['cpu']} %")
        if {"fa", "fb", "vfo", "split"} & new.keys() and "fa" in r and "fb" in r:
            b = r.get("vfo") == 1
            self.lbl_vfo.setText(f"VFO {'AB'[b]}   other: {fmt_freq(r['fa' if b else 'fb'])}"
                                 + ("   SPLIT" if r.get("split") else ""))
        if r.get("xs") != old_xs:
            self._stream_changed()
        if "proto" in new:
            self.page_log.connected(new["proto"], self.link.version, list(self.page_set.items.values()))
            self.page_srv.can_restore = new["proto"] >= 3
            self.link.zero_diag = new["proto"] >= 3             # also tells which radio it is
            if new["proto"] < 3:
                self.page_diag.clear("This firmware does not report diagnostics (v1.21 or later does)")
        if "can_ptt" in new:
            self.btn_ptt.setEnabled(new["can_ptt"])
            if not new["can_ptt"]:
                self.btn_ptt.setToolTip("Needs firmware v1.20 or later")
        self._marks()

    def _on_status(self, st, text):
        was, self.online = self.online, st == "ok"
        if self.online and not was:         # also after a full-screen page, where contacts are made
            self._tab_changed()
        self.lbl_status.setText(text)
        self.lbl_status.setStyleSheet("color:" + {"ok": "#63d08a", "busy": "#f2c14e"}.get(st, "#a8adb5"))
        for p in self.panels:
            p.setEnabled(self.online)
        if st == "off":
            self._rec_stop("connection lost")
            self.spk.stop()
            self.cap.stop()
            self.page_srv.can_restore, self.page_srv.uid = False, ""
            self.page_diag.clear("Not connected")
            self.page_log.clear("Not connected")
            self.decoded.hide()
            for k in ("xs", "lo", "pitch", "sl_hz", "cw_rev"):      # may be another firmware next
                self.r.pop(k, None)
            self.raw.clear()

    def _on_menu(self, items):
        if items:
            self.page_set.build(items)
        else:
            self.page_set.message("This firmware does not offer its menu to the PC (v1.19 or later does)")

    def _on_menu_reply(self, slot, err):
        self.page_set.release(slot)
        if err:
            it = self.page_set.items.get(slot)
            self.statusBar().showMessage(f"{it.label if it else slot}: {err}", 5000)

    def _ports(self):
        keep = self.port.currentData()
        self.port.clear()
        for dev, desc, mine in radio_ports():
            self.port.addItem(f"{dev}  {'CSDR radio' if mine else desc[:24]}", (dev, mine))
            if keep and keep[0] == dev:
                self.port.setCurrentIndex(self.port.count() - 1)

    def _connect(self, on):
        d = self.port.currentData()
        if on and not d:
            self.btn_conn.setChecked(False)
            return
        self.btn_conn.setText("Disconnect" if on else "Connect")
        self.port.setEnabled(not on)
        self.link.connect_to(d[0]) if on else self.link.disconnect_port()

    # ── spectrum ───────────────────────────────────────────────────────────
    def _dial(self):
        return self.r.get("freq", 14_200_000) + (self.r.get("rit", 0) if self.r.get("rit_on") else 0)

    def _band_hz(self):
        a, b = passband(self.r.get("mode", USB), self.r.get("fw", 3000), self._lo_cut(),
                        self._pitch(), self.r.get("cw_rev", False))
        s = self._dial() + self.r.get("shift", 0)
        return s + a, s + b

    def _marks(self):
        iq = self.r.get("xs") == IQ
        for it in self.scope.bands + self.scope.lines:
            it.setVisible(iq)
        if iq:
            self.scope.mark(self._dial(), self._band_hz())

    def _view(self, *_):
        s = self.span.currentData()
        if s is None:
            return
        iq = self.r.get("xs") == IQ
        self.cfg.setValue("span_iq" if iq else "span_demod", self.span.currentIndex())
        if not iq:
            self.scope.ps.setXRange(0, s, padding=0)
            return
        # zoomed in, keep the listening frequency in view (in AM it is not the centre)
        c = self.scope.centre or self.centres[-1][1]
        mid = c if s >= 48000 else max(c - 24000 + s / 2, min(c + 24000 - s / 2, self._dial()))
        self.scope.ps.setXRange(mid - s / 2, mid + s / 2, padding=0)

    def _tick(self):
        self.link.beat()
        if self.btn_rec.isChecked():
            if self.rec.active:
                s = self.rec.samples // RATE
                self.btn_rec.setText(f"Stop {s // 60}:{s % 60:02d}")
            else:
                self._rec_stop()
        note = ""
        now = time.monotonic()
        if self.online and "xs" in self.r and not self.cap.active and now > self.cap_retry:
            self.cap_retry = now + 3.0
            self.spk.stop()             # start() restarts PortAudio
            try:
                self.cap.start()
                self._spk_list()
                self.cap_err = ""
            except Exception as e:      # PortAudio, or no such device yet
                self.cap_err = f"USB audio: {e}"
        self._spk_tick(now)
        if self.online and self.r.get("tx"):
            note = "Transmitting: the spectrum is paused"
        elif self.online and self.cap.active:
            x = self.cap.last(self.fft.currentData())
            if x is not None:
                note = self._draw(x, now)
        self.lbl_note.setText(note or " ")
        self.lbl_cap.setText(self.cap_err or self.spk_err
                             or (f"capture losses: {self.cap.lost}" if self.cap.lost else ""))

    def _draw(self, x, now):
        args = (self.smooth.value() / 100, self.peak.isChecked(), self.range.value())
        if self.r.get("xs") != IQ:
            db, df = spectrum(x[:, 0])
            self.scope.add(db, df, 0, 0, *args)
            return ""
        z = self.balance(x, self.image_fix.isChecked())
        db, df = spectrum(z)
        # the samples lag behind the dial: use the centre they were taken at
        centre = next((c for t, c in reversed(self.centres) if t <= now - LAG_S), self.centres[0][1])
        moved = centre != self.scope.centre
        self.scope.add(db, df, centre, -RATE / 2, *args)
        if moved:
            self._view()
        return ("I and Q carry the same signal, so the spectrum is mirrored: no RF from the mixer"
                if self.balance.same else "")

    # ── flash jobs ─────────────────────────────────────────────────────────
    def _job(self, name, total, fn):
        def run(tool):
            tool.total = total
            return fn(tool)
        if self.bar.isVisible():
            return
        self.bar.setValue(0)
        self.bar.show()
        self.link.job(name, run)

    def _on_job(self, name, result, err):
        self.bar.hide()
        if self.page_log.on_job(name, result, err):
            return
        if err:
            self._log(f"{name}: FAILED - {err}")
            QMessageBox.warning(self, name, err)
            return
        self._log(f"{name}: done" + (f" - {result}" if isinstance(result, str) else ""))
        if isinstance(result, Image.Image):
            self._preview(result)

    def _log(self, s):
        for w in (self.log_logo, self.log_flash, self.page_srv.log):
            w.appendPlainText(time.strftime("%H:%M:%S  ") + s)

    def _ask(self, title, text):
        return QMessageBox.question(self, title, text) == QMessageBox.Yes

    def _logo_tab(self):
        page = QWidget()
        v = QVBoxLayout(page)
        row = QHBoxLayout()
        v.addLayout(row)
        row.addWidget(QPushButton("Upload image…", clicked=self._logo_up))
        row.addWidget(QPushButton("Read from radio", clicked=self._logo_read))
        row.addWidget(QPushButton("Save as PNG…", clicked=self._logo_save))
        row.addWidget(QPushButton("Erase (built-in splash)", clicked=self._logo_erase))
        row.addStretch(1)
        self.logo = QLabel("No image")
        self.logo.setFixedSize(ft.LOGO_W, ft.LOGO_H)
        self.logo.setAlignment(Qt.AlignCenter)
        self.logo.setStyleSheet("background:#000; border:1px solid #3c4149; color:#a8adb5")
        v.addWidget(self.logo)
        self.log_logo = QPlainTextEdit(readOnly=True, maximumBlockCount=500)
        v.addWidget(self.log_logo, 1)
        self.logo_img = None
        return page

    def _preview(self, im):
        self.logo_img = im.convert("RGB")
        d = self.logo_img.tobytes()
        q = QImage(d, im.width, im.height, im.width * 3, QImage.Format_RGB888)
        self.logo.setPixmap(QPixmap.fromImage(q.copy()))

    LOGO_BYTES = ft.LOGO_W * ft.LOGO_H * 2
    LOGO_AREA = ft.FLASH_ADDR_LOGO_END - ft.FLASH_ADDR_LOGO

    def _logo_up(self):
        path, _ = QFileDialog.getOpenFileName(self, "Logo", "", "Images (*.png *.jpg *.jpeg *.bmp)")
        if not path:
            return
        try:
            raw = ft.FlashTool.image_to_rgb565(path, ft.LOGO_W, ft.LOGO_H)
        except (OSError, ValueError) as e:
            QMessageBox.warning(self, "Logo", str(e))
            return
        self._preview(ft.FlashTool.rgb565_to_image(raw, ft.LOGO_W, ft.LOGO_H))
        if not self._ask("Logo", "Replace the boot logo with this picture?\n"
                                 "Receive audio may click while the flash is erased."):
            return

        def run(t):
            t.erase_range(ft.FLASH_ADDR_LOGO, len(raw), verbose=False)
            t.write_binary(ft.FLASH_ADDR_LOGO, raw, verbose=False)
            if t.read(ft.FLASH_ADDR_LOGO, len(raw)) != raw:
                raise RuntimeError("the logo read back is different")
            return "verified"
        self._job("Logo upload", 3 * len(raw), run)

    def _logo_read(self):
        self._job("Logo read", self.LOGO_BYTES, lambda t: t.rgb565_to_image(
            t.read(ft.FLASH_ADDR_LOGO, self.LOGO_BYTES), ft.LOGO_W, ft.LOGO_H))

    def _logo_save(self):
        if self.logo_img is None:
            return
        path, _ = QFileDialog.getSaveFileName(self, "Save logo", "logo.png", "PNG (*.png)")
        if path:
            self.logo_img.save(path)

    def _logo_erase(self):
        if self._ask("Logo", "Erase the boot logo?  The radio then shows its built-in splash."):
            self._job("Logo erase", self.LOGO_AREA, lambda t: t.logo_erase(verbose=False))

    def _flash_tab(self):
        page = QWidget()
        v = QVBoxLayout(page)
        f = QFormLayout()
        v.addLayout(f)
        self.addr = QLineEdit(f"0x{ft.FLASH_ADDR_FREE:06X}")
        self.len = QLineEdit("4096")
        f.addRow("Address", self.addr)
        f.addRow("Length", self.len)
        row = QHBoxLayout()
        v.addLayout(row)
        row.addWidget(QPushButton("Chip ID", clicked=lambda: self._job(
            "Chip ID", 0, lambda t: f"0x{t.chip_id():08X}")))
        row.addWidget(QPushButton("Read to file…", clicked=self._flash_read))
        row.addWidget(QPushButton("Write file…", clicked=self._flash_write))
        row.addWidget(QPushButton("Erase", clicked=self._flash_erase))
        row.addStretch(1)
        self.log_flash = QPlainTextEdit(readOnly=True, maximumBlockCount=500)
        v.addWidget(self.log_flash, 1)
        return page

    def _unlock_flash(self):
        if self.tabs.indexOf(self.tab_flash) < 0:
            code, ok = QInputDialog.getText(self, "Flash operations", "Code:", QLineEdit.Password)
            if not ok:
                return
            if hashlib.sha256(code.encode()).hexdigest() != _LOCK_HASH:
                QMessageBox.warning(self, "Flash operations", "Wrong code.")
                return
            self.tabs.addTab(self.tab_flash, "Flash")
        self.tabs.setCurrentWidget(self.tab_flash)

    def _range(self, length=None):
        try:
            a = int(self.addr.text(), 0)
            n = int(self.len.text(), 0) if length is None else length
            if a < 0 or n <= 0 or a + n > ft.FLASH_SIZE:
                raise ValueError
            return a, n
        except ValueError:
            QMessageBox.warning(self, "Flash", "Address or length is not valid.")
            return None

    def _sure(self, what, a, n):
        used = ft.regions_touched(a, n)
        return self._ask("Flash", f"{what} 0x{a:06X}, {n} bytes?" + (
            "\n\nWARNING: the radio uses this area: " + ", ".join(used) if used else ""))

    def _flash_read(self):
        r = self._range()
        path = r and QFileDialog.getSaveFileName(self, "Save", "flash.bin", "Binary (*.bin)")[0]
        if path:
            def run(t):
                t.check_range(*r)
                data = t.read(*r)
                with open(path, "wb") as fh:
                    fh.write(data)
                return f"{len(data)} bytes in {path}"
            self._job("Flash read", r[1], run)

    def _flash_write(self):
        path, _ = QFileDialog.getOpenFileName(self, "Write file", "", "All files (*)")
        if not path:
            return
        with open(path, "rb") as fh:
            data = fh.read()
        r = self._range(len(data))
        if r and self._sure("Erase and write", *r):
            def run(t):
                t.check_range(*r)
                t.erase_range(r[0], r[1], verbose=False)
                t.write_binary(r[0], data, verbose=False)
                if t.read(*r) != data:
                    raise RuntimeError("the data read back is different")
                return f"{r[1]} bytes verified"
            self._job("Flash write", 3 * r[1], run)

    def _flash_erase(self):
        r = self._range()
        if r and self._sure("Erase", *r):
            def run(t):
                t.check_range(*r)
                t.erase_range(*r, verbose=False)
            self._job("Flash erase", r[1], run)

    def closeEvent(self, e):
        if self.bar.isVisible() or self.page_srv.busy:
            QMessageBox.information(self, "CSDR Control", "Wait for the flash operation to finish.")
            e.ignore()
            return
        self.timer.stop()
        self._rec_stop()
        self.link.gui_ptt(False)
        self.rig.stop()
        for k, v in (("tx_limit", self.tx_limit.currentIndex()), ("step", self.step.currentIndex()), ("fft", self.fft.currentIndex()),
                     ("smooth", self.smooth.value()), ("range", self.range.value()), ("speaker_vol", self.spk_vol.value())):
            self.cfg.setValue(k, v)
        self.spk.stop()
        self.cap.stop()
        self.link.close()
        e.accept()


def make_app():
    app = QApplication.instance() or QApplication(sys.argv)
    app.setStyle("Fusion")
    pal = QPalette(QColor("#3a3f47"), QColor("#17191c"))
    pal.setColor(QPalette.Base, QColor("#2a2e34"))
    for role in (QPalette.Highlight, QPalette.Accent):
        pal.setColor(role, QColor("#c77700"))
    app.setPalette(pal)
    app.setStyleSheet(STYLE)
    pg.setConfigOptions(background="#0c0d0f", foreground="#a8adb5", antialias=False)
    return app
