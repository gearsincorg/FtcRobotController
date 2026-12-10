@echo off
rem Makes both Hive videos (Sequences A/B/C, and the two preload pairings).  Double-click it; it can be run from anywhere.
rem Needs Node, Chrome or Edge, and Python with opencv-python and numpy (see render.mjs).
setlocal
title Making Hive videos
cd /d "%~dp0..\.."
set FAILED=

echo.
echo Video 1 of 2: Sequences A, B and C  (about 3 minutes)
node tools\hive_video\render.mjs
if errorlevel 1 set FAILED=1

echo.
echo Video 2 of 2: Corner preload and Front preload  (about 2 minutes)
node tools\hive_video\render.mjs --set preload
if errorlevel 1 set FAILED=1

echo.
if defined FAILED (
  echo *** SOMETHING FAILED: see the messages above. ***
  echo If a video is open in a player, close it and run this again.
) else (
  echo Done.  The videos are:
  echo   %CD%\doc\AutoSequences_720.mp4
  echo   %CD%\doc\PreloadSequences_720.mp4
)
echo.
pause
if defined FAILED exit /b 1
