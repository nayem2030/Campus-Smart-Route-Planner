@echo off
cd /d "%~dp0"
where gcc >nul 2>nul
if errorlevel 1 (
  echo ERROR: gcc paoa jachche na. MinGW / w64devkit install kore PATH e add koro.
  pause
  exit /b 1
)
taskkill /f /im planner.exe >nul 2>nul
echo Building...
gcc main.c -o planner.exe -std=gnu99 -O2 -Wall -I raylib\include -L raylib\lib -lraylib -lopengl32 -lgdi32 -lwinmm -lshell32
if errorlevel 1 (
  echo.
  echo BUILD FAILED - upore error ta dekho
  pause
  exit /b 1
)
echo Build OK. Starting...
planner.exe
if errorlevel 1 pause
