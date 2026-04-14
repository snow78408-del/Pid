@echo off
setlocal

cd /d "%~dp0"

where py >nul 2>nul
if %errorlevel%==0 (
    py -3 "%~dp0run.py"
) else (
    python "%~dp0run.py"
)

if errorlevel 1 (
    echo.
    echo Startup failed. Press any key to exit.
    pause >nul
)

endlocal
