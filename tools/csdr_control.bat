@echo off
rem CSDR Control.  The first run makes a Python environment outside the project.
set VENV=%LOCALAPPDATA%\csdr_venv
if not exist "%VENV%\Scripts\python.exe" python -m venv "%VENV%" || goto fail
"%VENV%\Scripts\python.exe" -c "import PySide6, pyqtgraph, sounddevice, serial, numpy, PIL" 2>nul || "%VENV%\Scripts\python.exe" -m pip install -r "%~dp0csdr_control\requirements.txt" || goto fail
start "" "%VENV%\Scripts\pythonw.exe" "%~dp0csdr_control"
exit /b 0
:fail
echo Setup failed: Python 3.10 or newer and an internet connection are needed.
pause
