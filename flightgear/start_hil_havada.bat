@echo off
REM ============================================================
REM  HIL kopru icin: FlightGear'i Ankara Esenboga (LTAC) ustunde, havada
REM  (6500 ft MSL, 95 kt, dogu yonunde) baslatir.
REM    cikis : hil_sensor_out (tam durum, 100 Hz) -> UDP 5500
REM    giris : hil_ctrl_in    (aileron, elevator, rudder, throttle) <- UDP 5501
REM
REM  hil_sensor_out.xml FG_ROOT\Protocol\ altinda olmali:
REM    %USERPROFILE%\FlightGear\Downloads\fgdata_2024_1\Protocol\
REM  (repo'daki flightgear\hil_sensor_out.xml degisirse oraya tekrar kopyala)
REM
REM  Motor havada calismaz baslar; bridge/tools/sil_fly.py telnet uzerinden
REM  c172p.autostart() cagirarak calistirir. Yoksa ucak suzulur.
REM
REM  Irtifa 5800 ft (~1770 m): 6500 ft'te ince havada motor zayif, kurtarma sonrasi
REM  tirmanista hiz 28,6 m/s'ye dustu (2026-11-04). Asagidaki 6500 ft notu eski deger.
REM  Yer: LTAC referans noktasi (40.1281N 32.9951E, meydan ~953 m). 6500 ft =
REM  ~1980 m MSL, meydanin ~1000 m ustu; doguya 160 s'lik ucus (~7 km) bolgedeki
REM  tepeleri rahat asar. --airport yerine lat/lon: --airport pist yonunu
REM  dayatabiliyor, heading 90 kalsin. Yer degisirse bridge/transform
REM  MAG_NED_UT ve autopilot.c declination da degismeli (manyetik alan).
REM  Sahne (arazi) bir kez indirilmis olmali: flightgear\sahne_indir_LTAC.bat
REM
REM  Hava sabit (--metar): ruzgarsiz, meydanda 9 C (~ISA), 1013 hPa. Bunsuz FG
REM  LTAC'ta havayi sicak kuruyor (deniz seviyesi 26 C) ve c172p.autostart()
REM  karisimi buna gore ayarlayinca motor tam gazda durabiliyor (2026-10-26
REM  provasi: gaz 1,0'da hiz 24 m/s, -4 m/s). Sabit hava ayrica her kosuyu ayni
REM  kosulda yapar (tekrarlanabilirlik).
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
  --lat=40.1281 ^
  --lon=32.9951 ^
  --altitude=5800 ^
  --vc=95 ^
  --heading=90 ^
  --in-air ^
  --timeofday=noon ^
  --disable-ai-traffic ^
  --disable-real-weather-fetch ^
  --metar="LTAC 261200Z 00000KT 9999 SKC 09/M03 Q1013" ^
  --disable-terrasync ^
  --prop:/sim/current-view/view-number=2 ^
  --telnet=5500 ^
  --generic=socket,out,100,127.0.0.1,5500,udp,hil_sensor_out ^
  --generic=socket,in,100,,5501,udp,hil_ctrl_in
