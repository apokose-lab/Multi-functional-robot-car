@echo off
chcp 65001 >nul
echo Starting Robot Cleaner V2 Mission Control...
set "controller=%~dp0build\robot_cleaner_pc.exe"
if not exist "%controller%" set "controller=%~dp0build-local\robot_cleaner_pc.exe"
start "" /B "%controller%"
