@echo off
setlocal
cd /d "%~dp0"
set "PY=python"
python -c "import sys; assert sys.version_info >= (3,8)" >nul 2>&1 || set "PY=py -3"
%PY% -c "import sys; assert sys.version_info >= (3,8)" || goto fail
%PY% -c "import numpy,lz4.frame" >nul 2>&1
if errorlevel 1 (
  %PY% -m pip install -r requirements-win.txt || goto fail
)
start "" /b cmd /c "timeout /t 2 /nobreak >nul & start http://127.0.0.1:8080"
%PY% -m web_console.server --mode auto --port 8080
if errorlevel 1 goto fail
exit /b 0
:fail
echo Check Python 3.8+ and pip dependencies.
pause
exit /b 1
