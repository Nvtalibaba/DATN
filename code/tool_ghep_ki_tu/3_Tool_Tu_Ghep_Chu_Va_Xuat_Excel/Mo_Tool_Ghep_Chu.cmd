@echo off
setlocal EnableExtensions
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONUTF8=1"
set "TOOL_DIR=%~dp0"
set "PYW_ENTRY=%TOOL_DIR%Mo_Tool_Ghep_Chu.pyw"
set "PY_ENTRY=%TOOL_DIR%code_py\tool_ghep_chu_xuat_excel.py"

for /f "delims=" %%P in ('where pythonw.exe 2^>nul') do (
  start "" "%%~fP" -B -X utf8 "%PYW_ENTRY%"
  exit /b 0
)

for %%D in (
  "%LOCALAPPDATA%\Programs\Python\Python312\pythonw.exe"
  "%LOCALAPPDATA%\Programs\Python\Python313\pythonw.exe"
  "%LOCALAPPDATA%\Programs\Python\Python311\pythonw.exe"
  "%LOCALAPPDATA%\Programs\Python\Python314\pythonw.exe"
) do (
  if exist "%%~fD" (
    start "" "%%~fD" -B -X utf8 "%PYW_ENTRY%"
    exit /b 0
  )
)

where pyw.exe >nul 2>nul
if not errorlevel 1 (
  start "" pyw.exe -3 -B -X utf8 "%PYW_ENTRY%"
  exit /b 0
)

where python.exe >nul 2>nul
if not errorlevel 1 (
  python.exe -B -X utf8 "%PY_ENTRY%"
  if errorlevel 1 pause
  exit /b %errorlevel%
)

echo [LOI] Khong tim thay Python 3 tren may. Hay cai Python 3 (co tkinter, numpy, openpyxl, matplotlib, scipy).
pause
exit /b 1
