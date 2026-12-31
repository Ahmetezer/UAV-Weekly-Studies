@echo off
title Ruzgarli Havada Tek Dron - Yumusak Inis
wsl.exe -d Ubuntu-24.04 --cd "%~dp0." -- bash ./gorevi_baslat.sh
if errorlevel 1 pause
