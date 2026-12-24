@echo off
REM Universal talOS robot CLI front door (Windows CMD / PowerShell).
REM Runs stdlib Python directly while preserving the caller's working directory.
setlocal
where py >nul 2>nul
if %errorlevel%==0 (
  py -3 "%~dp0tools\robot.py" %*
  exit /b %errorlevel%
)
python "%~dp0tools\robot.py" %*
exit /b %errorlevel%
