"""CSDR Control: operate the radio from the PC (CAT + USB audio), boot logo, flash.

  tools\\csdr_control.bat             first run installs the packages
  python tools/csdr_control          with requirements.txt already installed
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]

from ui import Window, make_app  # noqa: E402


def main():
    app = make_app()
    w = Window()
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
