@echo off
title Tek Dron - Kup Engel - Ruzgarli Gazebo
wsl.exe -d Ubuntu-24.04 --cd "%~dp0." -- bash ./gorevi_baslat.sh
if errorlevel 1 pause
