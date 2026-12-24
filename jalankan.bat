@echo off
rem Menu untuk memakai program. Klik dua kali.
chcp 65001 >nul
cd /d "%~dp0"
title Pickup payload
if not exist .venv\terpasang call "%~dp0pasang.bat" diam || (pause & exit /b 1)
.venv\Scripts\python -X utf8 mulai.py %*
