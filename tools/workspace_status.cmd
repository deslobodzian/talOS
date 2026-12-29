@echo off
setlocal
where python >nul 2>&1
if %ERRORLEVEL%==0 (
  python "%~dp0workspace_status.py"
  exit /b 0
)
where py >nul 2>&1
if %ERRORLEVEL%==0 (
  py -3 "%~dp0workspace_status.py"
  exit /b 0
)
where python3 >nul 2>&1
if %ERRORLEVEL%==0 (
  python3 "%~dp0workspace_status.py"
  exit /b 0
)
exit /b 0
