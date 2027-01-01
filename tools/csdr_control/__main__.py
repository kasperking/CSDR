"""CSDR Control: operate the radio from the PC (CAT + USB audio), settings, backup, firmware.

  tools\\csdr_control.bat             first run installs the packages
  tools\\csdr_control_build.bat       makes a single .exe that needs no Python
  python tools/csdr_control          with requirements.txt already installed
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]

from PySide6.QtGui import QIcon  # noqa: E402

from ui import Window, make_app  # noqa: E402


def main():
    app = make_app()
    app.setWindowIcon(QIcon(os.path.join(HERE, "csdr.ico")))
    w = Window()
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
