@echo off
rem Pasang semua yang dibutuhkan di Windows 10/11 64-bit. Cukup klik dua kali, sekali saja per komputer. Semuanya masuk ke folder .venv di sini.
chcp 65001 >nul
cd /d "%~dp0"
title Pasang pickup payload
set KODE=1
echo.
if not exist requirements.txt (
  echo  GAGAL: ekstrak dulu berkas ZIP-nya, lalu jalankan pasang.bat dari folder hasil ekstrak.
  goto selesai
)
echo  [1/4] Mencari Python 3.11
call :cari
if not defined PY (
  echo        Belum ada. Dipasang lewat winget, butuh internet beberapa menit.
  winget install -e --id Python.Python.3.11 --scope user --accept-package-agreements --accept-source-agreements
  call :cari
)
if not defined PY (
  echo.
  echo  GAGAL: Python 3.11 tidak terpasang. Unduh "Windows installer 64-bit" versi 3.11 dari https://www.python.org/downloads/windows/ lalu jalankan pasang.bat lagi.
  goto selesai
)
echo  [2/4] Menyiapkan folder .venv
if not exist .venv\Scripts\python.exe %PY% -m venv .venv || goto gagal
echo  [3/4] Mengunduh paket, sekitar 60 MB. Bisa lama bila internetnya lambat
.venv\Scripts\python -m pip install --disable-pip-version-check --timeout 60 --retries 10 -r requirements.txt || goto gagal
echo ok> .venv\terpasang
echo  [4/4] Memeriksa program dan kecepatan komputer, sekitar 30 detik
.venv\Scripts\python -X utf8 mulai.py cek || goto gagal
echo.
echo  SELESAI. Berikutnya klik dua kali jalankan.bat
set KODE=0
goto selesai

:gagal
echo.
echo  GAGAL di langkah terakhir di atas. Periksa internet, lalu jalankan pasang.bat lagi.
:selesai
echo.
if not "%1"=="diam" pause
exit /b %KODE%

:cari
set PY=
for %%p in ("py -3.11" "%LOCALAPPDATA%\Programs\Python\Python311\python.exe" "%ProgramFiles%\Python311\python.exe") do (
  if not defined PY call :coba %%p
)
exit /b
:coba
set C=%~1
if exist "%C%" set C="%C%"
%C% -c "import sys; sys.exit(sys.version_info[:2] != (3, 11) or sys.maxsize < 2**32)" >nul 2>nul && set PY=%C%
exit /b
