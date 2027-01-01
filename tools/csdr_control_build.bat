@echo off
rem Makes tools\csdr_control\dist\CSDR_Control.exe, which runs without Python.
set VENV=%LOCALAPPDATA%\csdr_venv
set APP=%~dp0csdr_control
if not exist "%VENV%\Scripts\python.exe" python -m venv "%VENV%" || goto fail
"%VENV%\Scripts\python.exe" -m pip install -q -r "%APP%\requirements.txt" pyinstaller || goto fail
"%VENV%\Scripts\python.exe" -m PyInstaller --noconfirm --log-level WARN --onefile --windowed ^
  --name CSDR_Control --icon "%APP%\csdr.ico" --add-data "%APP%\csdr.ico;." ^
  --paths "%APP%" --paths "%~dp0." --exclude-module tkinter ^
  --distpath "%APP%\dist" --workpath "%TEMP%\csdr_control_build" --specpath "%TEMP%\csdr_control_build" ^
  "%APP%\__main__.py" || goto fail
echo Done: %APP%\dist\CSDR_Control.exe
exit /b 0
:fail
echo Build failed.
exit /b 1
