@echo off
REM ============================================================
REM  HIL kopru icin: FlightGear'i havada (5000 ft, 95 kt) baslatir.
REM    cikis : hil_sensor_out (tam durum, 100 Hz) -> UDP 5500
REM    giris : hil_ctrl_in    (aileron, elevator, rudder, throttle) <- UDP 5501
REM
REM  hil_sensor_out.xml FG_ROOT\Protocol\ altinda olmali:
REM    %USERPROFILE%\FlightGear\Downloads\fgdata_2024_1\Protocol\
REM  (repo'daki flightgear\hil_sensor_out.xml degisirse oraya tekrar kopyala)
REM
REM  Motor havada calismaz baslar; bridge/tools/sil_fly.py telnet uzerinden
REM  c172p.autostart() cagirarak calistirir. Yoksa ucak 5000 ft'ten suzulur.
REM  Telnet 5500 TCP'de, durum cikisi 5500 UDP'de; protokoller farkli,
REM  cakismazlar.
REM ============================================================

set FGFS_EXE="C:\Program Files\FlightGear 2024.1\bin\fgfs.exe"

if not exist %FGFS_EXE% (
  echo HATA: fgfs.exe bulunamadi: %FGFS_EXE%
  pause
  exit /b 1
)

%FGFS_EXE% ^
  --aircraft=c172p ^
  --altitude=5000 ^
  --vc=95 ^
  --heading=90 ^
  --in-air ^
  --timeofday=noon ^
  --disable-ai-traffic ^
  --disable-real-weather-fetch ^
  --disable-terrasync ^
  --telnet=5500 ^
  --generic=socket,out,100,127.0.0.1,5500,udp,hil_sensor_out ^
  --generic=socket,in,100,,5501,udp,hil_ctrl_in
