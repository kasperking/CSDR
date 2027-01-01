"""Backup, restore and firmware update page.  The update runs ST's own
STM32_Programmer_CLI, over ST-Link or over USB with the radio in DFU mode."""
import glob
import os
import re
import shutil
import struct

from PySide6.QtCore import QProcess, Signal
from PySide6.QtWidgets import (QCheckBox, QComboBox, QDialog, QDialogButtonBox, QFileDialog, QGroupBox,
                               QHBoxLayout, QLabel, QLineEdit, QMessageBox, QPlainTextEdit,
                               QPushButton, QVBoxLayout, QWidget)

import backup

FLASH, FLASH_LEN = 0x08000000, 0x200000
STLINK, DFU = "ST-Link", "USB (radio in DFU mode)"
ARGS = {STLINK: ["-c", "port=SWD"], DFU: ["-c", "port=USB1"]}
_VERSION = re.compile(rb"(v\d+\.\d+\w?)\0(\d{4}-\d\d-\d\d)\0")      # the HELLO answer


def find_programmer():
    exe = "STM32_Programmer_CLI.exe"
    hits = [shutil.which(exe)]
    for root in filter(None, {os.environ.get("ProgramFiles"), os.environ.get("ProgramFiles(x86)")}):
        hits.append(os.path.join(root, "STMicroelectronics", "STM32Cube", "STM32CubeProgrammer", "bin", exe))
    hits += glob.glob(r"C:\ST\STM32CubeIDE_*\STM32CubeIDE\plugins\*cubeprogrammer*\tools\bin" + "\\" + exe)
    return next((h for h in hits if h and os.path.isfile(h)), "")


def _segments(path):
    """[(address, bytes)] of an .elf, .hex or .bin file; ValueError if it is none."""
    with open(path, "rb") as f:
        d = f.read()
    ext = os.path.splitext(path)[1].lower()
    if ext == ".elf":
        if d[:6] != b"\x7fELF\x01\x01" or struct.unpack_from("<H", d, 18)[0] != 40:
            raise ValueError("not an ARM program")
        off, size, n = struct.unpack_from("<I", d, 28)[0], *struct.unpack_from("<HH", d, 42)
        out = []
        for i in range(n):
            typ, o, _v, pa, fs = struct.unpack_from("<5I", d, off + i * size)
            if typ == 1 and fs:
                out.append((pa, d[o:o + fs]))
        return out
    if ext == ".hex":
        out, base = [], 0
        for ln in d.split():
            r = bytes.fromhex(ln[1:].decode("ascii"))
            if ln[:1] != b":" or sum(r) & 0xFF or len(r) != r[0] + 5:
                raise ValueError("damaged .hex file")
            a, typ, x = r[1] << 8 | r[2], r[3], r[4:-1]
            if typ == 4:
                base = int.from_bytes(x, "big") << 16
            elif typ == 2:
                base = int.from_bytes(x, "big") << 4
            elif typ == 0:
                if out and out[-1][0] + len(out[-1][1]) == base + a:
                    out[-1][1].extend(x)
                else:
                    out.append((base + a, bytearray(x)))
        return [(a, bytes(b)) for a, b in out]
    if ext == ".bin":
        return [(FLASH, d)]
    raise ValueError("choose an .elf, .hex or .bin file")


def check_image(path):
    """(version, date) of a CSDR firmware file; ValueError says why it is not one."""
    try:
        seg = _segments(path)
    except (struct.error, IndexError, UnicodeDecodeError) as e:
        raise ValueError("damaged file") from e
    if not seg or any(a < FLASH or a + len(b) > FLASH + FLASH_LEN for a, b in seg):
        raise ValueError("does not fit the radio's program memory")
    start = next((b for a, b in seg if a == FLASH), b"")
    if len(start) < 8:
        raise ValueError("no start vector")
    sp, pc = struct.unpack_from("<II", start)
    if not 0x20000000 <= sp <= 0x20020000 or not (pc & 1 and FLASH < pc < FLASH + FLASH_LEN):
        raise ValueError("no valid start vector")
    for _, b in seg:
        m = _VERSION.search(b)
        if m:
            return m[1].decode(), m[2].decode()
    raise ValueError("not a CSDR firmware v1.19 or later")


class RestoreDialog(QDialog):
    def __init__(self, parent, meta, data, uid):
        super().__init__(parent)
        self.setWindowTitle("Restore")
        v = QVBoxLayout(self)
        v.addWidget(QLabel(f"Backup of {meta.get('created', '?')}, firmware {meta.get('version', '?')}"))
        same = bool(uid) and meta.get("uid") == uid
        if not same:
            w = QLabel("This backup is from another radio, or from a radio that is not known.  Calibration, "
                       "PA bias and protection limits belong to one radio: on another one they can "
                       "overdrive the output stage.")
            w.setStyleSheet("color:#f2c14e")
            w.setWordWrap(True)
            v.addWidget(w)
        self.boxes = {}
        for n in data:
            b = QCheckBox(backup.AREAS[n][2], checked=same or not backup.AREAS[n][3])
            self.boxes[n] = b
            v.addWidget(b)
        v.addWidget(QLabel("The present contents are saved first.  The radio then restarts."))
        bb = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        bb.button(QDialogButtonBox.Ok).setText("Restore")
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        v.addWidget(bb)

    def chosen(self):
        return [n for n, b in self.boxes.items() if b.isChecked()]


class ServicePage(QWidget):
    make_backup = Signal(str)               # file
    restore = Signal(dict)                  # area -> bytes
    updating = Signal(bool)                 # the programmer runs: let go of the radio

    def __init__(self, cfg):
        super().__init__()
        self.cfg, self.uid, self.can_restore, self.may_update = cfg, "", False, lambda: ""
        self.proc = None
        v = QVBoxLayout(self)

        box = QGroupBox("Backup")
        b = QVBoxLayout(box)
        row = QHBoxLayout()
        b.addLayout(row)
        row.addWidget(QPushButton("Back up the radio…", clicked=self._backup))
        row.addWidget(QPushButton("Restore…", clicked=self._restore))
        t = QLabel("Settings, calibration, tuner memory, SWR calibration and boot logo in one file")
        t.setStyleSheet("color:#a8adb5")
        row.addWidget(t)
        row.addStretch(1)
        v.addWidget(box)

        box = QGroupBox("Firmware update")
        b = QVBoxLayout(box)
        row = QHBoxLayout()
        b.addLayout(row)
        self.file = QLineEdit(cfg.value("fw_file", ""))
        self.file.setPlaceholderText("Firmware file (.elf, .hex, .bin)")
        row.addWidget(self.file, 1)
        row.addWidget(QPushButton("Choose…", clicked=self._choose))
        row = QHBoxLayout()
        b.addLayout(row)
        row.addWidget(QLabel("Over"))
        self.how = QComboBox()
        self.how.addItems(ARGS)
        self.how.setMinimumWidth(200)
        row.addWidget(self.how)
        self.go = QPushButton("Update", clicked=self._update)
        row.addWidget(self.go)
        row.addStretch(1)
        t = QLabel("DFU mode: switch the radio off, hold PW and the encoder knob, and switch it on.  "
                   "Settings and calibration stay as they are.")
        t.setStyleSheet("color:#a8adb5")
        b.addWidget(t)
        v.addWidget(box)
        self.log = QPlainTextEdit(readOnly=True, maximumBlockCount=1000)
        v.addWidget(self.log, 1)

    @property
    def busy(self):
        return self.proc is not None

    def _backup(self):
        p, _ = QFileDialog.getSaveFileName(self, "Back up the radio", backup.time.strftime("csdr_%Y-%m-%d.csdrbak"),
                                           "CSDR backup (*.csdrbak)")
        if p:
            self.make_backup.emit(p)

    def _restore(self):
        if not self.can_restore:
            QMessageBox.information(self, "Restore", "Needs a connected radio with firmware v1.21 or later")
            return
        p, _ = QFileDialog.getOpenFileName(self, "Restore", "", "CSDR backup (*.csdrbak)")
        if not p:
            return
        try:
            meta, data = backup.load(p)
        except backup.BadFile as e:
            QMessageBox.warning(self, "Restore", str(e))
            return
        d = RestoreDialog(self, meta, data, self.uid)
        if d.exec() and d.chosen():
            self.restore.emit({n: data[n] for n in d.chosen()})

    def _choose(self):
        p, _ = QFileDialog.getOpenFileName(self, "Firmware", self.file.text(), "Firmware (*.elf *.hex *.bin)")
        if p:
            self.file.setText(p)

    def _update(self):
        path = self.file.text().strip().strip('"')
        why = self.may_update()
        if why:
            QMessageBox.information(self, "Firmware update", why)
            return
        try:
            ver, date = check_image(path)
        except (OSError, ValueError) as e:
            QMessageBox.warning(self, "Firmware update", f"{path}\n\n{e}")
            return
        exe = self.cfg.value("programmer", "") or find_programmer()
        if not os.path.isfile(exe):
            exe, _ = QFileDialog.getOpenFileName(self, "Where is STM32CubeProgrammer?", "",
                                                 "STM32_Programmer_CLI.exe")
            if not exe:
                return
            self.cfg.setValue("programmer", exe)
        how = self.how.currentText()
        if QMessageBox.question(self, "Firmware update",
                                f"Write firmware {ver} ({date}) over {how}?\n\n"
                                "Do not switch the radio off meanwhile.") != QMessageBox.Yes:
            return
        self.cfg.setValue("fw_file", path)
        self.run(exe, how, path)

    def run(self, exe, how, path):
        self.updating.emit(True)
        self.go.setEnabled(False)
        args = [*ARGS[how], "-w", os.path.normpath(path),
                *([hex(FLASH)] if path.lower().endswith(".bin") else []), "-v", "-rst"]
        self.out = ""
        self.proc = QProcess(self)
        self.proc.setProcessChannelMode(QProcess.MergedChannels)
        self.proc.readyReadStandardOutput.connect(self._read)
        self.proc.finished.connect(self._done)
        self.proc.errorOccurred.connect(lambda e: self._done(-1) if e == QProcess.FailedToStart else None)
        self.log.appendPlainText("STM32_Programmer_CLI " + " ".join(args))
        self.proc.start(exe, args)

    def _read(self):
        t = bytes(self.proc.readAllStandardOutput()).decode("latin1")
        self.out += t
        t = re.sub(r"\x1b\[[0-9;]*m|[^\x20-\x7e\n]", "", t.replace("\r", "\n"))
        for ln in t.split("\n"):
            if ln.strip() and "%" not in ln:
                self.log.appendPlainText(ln.rstrip())

    def _done(self, code, *_):
        if self.proc is None:
            return
        self._read()
        ok = code == 0 and "verified successfully" in self.out
        self.proc.deleteLater()
        self.proc = None
        self.go.setEnabled(True)
        self.log.appendPlainText("UPDATE DONE" if ok else "UPDATE FAILED.  The radio may not start: update it again")
        self.updating.emit(False)
        if not ok:
            QMessageBox.warning(self, "Firmware update", "The update failed, see the log on this page.")
