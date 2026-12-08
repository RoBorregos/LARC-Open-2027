@echo off
rem Open this repo in VS Code and run the Jetson deploy in its terminal (docs/DEPLOY.md).
rem   vscode-jetson.bat          sync + colcon build on the Jetson
rem   vscode-jetson.bat test     ... + colcon test
rem   vscode-jetson.bat flash    ... + flash the Teensy
rem   vscode-jetson.bat open     only open VS Code
rem The first time, VS Code asks to "Allow automatic tasks" for this folder: allow it. If this folder is
rem already open in VS Code, close that window first (the task runs when the folder opens), or use
rem Ctrl+Shift+B there instead.
setlocal
cd /d "%~dp0"
set "MODE=%~1"
if "%MODE%"=="" set "MODE=deploy"
if /i not "%MODE%"=="deploy" if /i not "%MODE%"=="test" if /i not "%MODE%"=="flash" if /i not "%MODE%"=="open" (
  echo usage: %~nx0 [deploy^|test^|flash^|open]
  exit /b 2
)
where code >nul 2>nul || (
  echo VS Code's "code" command was not found. Install VS Code with "Add to PATH" enabled.
  pause
  exit /b 1
)
if not exist "C:\Program Files\Git\bin\bash.exe" (
  echo Git Bash was not found at C:\Program Files\Git. Install Git for Windows.
  pause
  exit /b 1
)
if /i not "%MODE%"=="open" (
  if not exist ".vscode" mkdir ".vscode"
  >".vscode\.deploy-on-open" echo %MODE%
)
call code "%~dp0."
endlocal
