@echo off
chcp 65001 >nul
setlocal
set "PYTHONDONTWRITEBYTECODE=1"
cd /d "%~dp0"

where python >nul 2>&1
if %errorlevel%==0 (
    python -B "%~dp0do_tan_so_rieng_encoder.py"
    set "RC=%errorlevel%"
) else (
    where py >nul 2>&1
    if %errorlevel%==0 (
        py -3 -B "%~dp0do_tan_so_rieng_encoder.py"
        set "RC=%errorlevel%"
    ) else (
        echo [LOI] Khong tim thay Python 3 trong PATH!
        pause
        exit /b 1
    )
)

if not "%RC%"=="0" (
    echo.
    echo [LOI] Chuong trinh ket thuc voi ma loi %RC%.
    pause
)
exit /b %RC%
