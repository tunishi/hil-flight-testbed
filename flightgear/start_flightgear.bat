@echo off
REM ============================================================
REM  FlightGear'i havada, iki yonlu UDP protokolleriyle baslatir.
REM
REM  ONCE fgfs.exe yolunu asagida FGFS_EXE'de kendi kurulumuna
REM  gore duzelt. Bulmak icin: FlightGear kisayolu (masaustu veya
REM  Baslat menusu) -> sag tik -> Ozellikler -> "Hedef" alani.
REM ============================================================

set FGFS_EXE="C:\Program Files\FlightGear 2024.1\bin\fgfs.exe"

if not exist %FGFS_EXE% (
  echo HATA: fgfs.exe bulunamadi: %FGFS_EXE%
  echo Bu dosyanin basindaki FGFS_EXE satirini kendi kurulumuna gore duzelt.
  pause
  exit /b 1
)

%FGFS_EXE% ^
  --aircraft=c172p ^
  --altitude=500 --units-meters ^
  --vc=90 ^
  --heading=90 ^
  --in-air ^
  --timeofday=noon ^
  --disable-ai-traffic ^
  --disable-real-weather-fetch ^
  --disable-terrasync ^
  --prop:/engines/engine[0]/running=true ^
  --prop:/controls/engines/engine[0]/throttle=0.7 ^
  --prop:/controls/engines/engine[0]/mixture=1 ^
  --generic=socket,out,5,127.0.0.1,5500,udp,hil_state_out ^
  --generic=socket,in,5,,5501,udp,hil_ctrl_in

pause
