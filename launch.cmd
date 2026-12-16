@echo off
setlocal EnableExtensions
rem One-click Windows entry point for the local drone-swarm launcher.
rem Prefer the project virtualenv, then "python", then the Windows "py -3" launcher.
chcp 65001 >nul 2>nul
cd /d "%~dp0"

set "PYTHON_CMD="
if exist ".venv\Scripts\python.exe" (
    set "PYTHON_CMD=.venv\Scripts\python.exe"
    goto :check_python
)
where python >nul 2>nul
if not errorlevel 1 (
    set "PYTHON_CMD=python"
    goto :check_python
)
where py >nul 2>nul
if not errorlevel 1 (
    set "PYTHON_CMD=py -3"
    goto :check_python
)

echo [launch.cmd] Python 3.10+ was not found.
echo [launch.cmd] Install Python from https://www.python.org/downloads/ or create .venv,
echo [launch.cmd] then run launch.cmd again from this project directory.
pause
exit /b 1

:check_python
%PYTHON_CMD% --version >nul 2>nul
if errorlevel 1 (
    echo [launch.cmd] Found "%PYTHON_CMD%" but it could not be started.
    echo [launch.cmd] Check your Python installation or remove the broken .venv.
    pause
    exit /b 1
)

%PYTHON_CMD% run_launcher.py %*
set "EXITCODE=%ERRORLEVEL%"
if not "%EXITCODE%"=="0" (
    echo.
    echo [launch.cmd] Launcher exited with code %EXITCODE%.
    pause
)
exit /b %EXITCODE%
