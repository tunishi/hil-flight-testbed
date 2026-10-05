@echo off
REM ============================================================
REM  DEMO: FlightGear'i havada (5000 ft, 95 kt) iki yonlu UDP
REM  protokolleriyle baslatir. Bridge roll testi icin kullanilir.
REM
REM  Kullanim:
REM    1) ONCE acik kalmis udp_bridge_test.py olmadigindan emin ol.
REM       (Arkada calisan bir bridge, ucagi acilir acilmaz yatirir.)
REM    2) Bu dosyayi calistir, ucak havada duz giderken bekle.
REM    3) Ayri bir PowerShell'de: python udp_bridge_test.py
REM    4) Roll'un saga dogru degistigini goster, Ctrl+C ile durdur.
REM
REM  Not: Havada motor calismiyor; ucak 5000 ft'ten yavasca suzulur
REM  (~4-5 dakika). Demo icin yeterli sure.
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
  --generic=socket,out,5,127.0.0.1,5500,udp,hil_state_out ^
  --generic=socket,in,5,,5501,udp,hil_ctrl_in

pause
