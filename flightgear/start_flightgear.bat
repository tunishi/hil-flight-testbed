@echo off
REM ============================================================
REM  FlightGear'i havada, iki yonlu UDP protokolleriyle baslatir.
REM
REM  ONCE fgfs.exe yolunu asagida FGFS_EXE'de kendi kurulumuna
REM  gore duzelt. Bulmak icin: FlightGear kisayolu (masaustu veya
REM  Baslat menusu) -> sag tik -> Ozellikler -> "Hedef" alani.
REM
REM  Motor: komut satiri --prop ile motor ayari uygulanmiyor (uçak
REM  yuklenirken sifirlaniyor). Bu yuzden simulasyon acildiktan sonra
REM  engine_start.py telnet uzerinden motoru calistirir.
REM ============================================================

set FGFS_EXE="C:\Program Files\FlightGear 2024.1\bin\fgfs.exe"

if not exist %FGFS_EXE% (
  echo HATA: fgfs.exe bulunamadi: %FGFS_EXE%
  echo Bu dosyanin basindaki FGFS_EXE satirini kendi kurulumuna gore duzelt.
  pause
  exit /b 1
)

start "" %FGFS_EXE% ^
  --aircraft=c172p ^
  --airport=LFMD ^
  --heading=270 ^
  --timeofday=noon ^
  --disable-ai-traffic ^
  --disable-real-weather-fetch ^
  --disable-terrasync ^
  --telnet=5500 ^
  --generic=socket,out,5,127.0.0.1,5500,udp,hil_state_out ^
  --generic=socket,in,5,,5501,udp,hil_ctrl_in

python "%~dp0engine_start.py" > "%~dp0engine_start.log" 2>&1
type "%~dp0engine_start.log"

pause
