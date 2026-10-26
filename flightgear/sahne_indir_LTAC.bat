@echo off
REM ============================================================
REM  Bir kerelik: Ankara Esenboga (LTAC) cevresinin sahnesini (arazi, meydan,
REM  nesneler) TerraSync ile indirir. Demo/HIL betikleri --disable-terrasync
REM  ile calisir, cunku ucus sirasinda indirme FlightGear'i dondurur.
REM
REM  FlightGear yerde LTAC'ta acilir. Arazi gorunup ekran duzelene kadar
REM  (ilk seferde birkac dakika) acik birak, sonra kapat. Indirilenler:
REM    %USERPROFILE%\FlightGear\Downloads\TerraSync\Terrain\e030n40\
REM ============================================================

set FGFS_EXE="C:\Program Files\FlightGear 2024.1\bin\fgfs.exe"

%FGFS_EXE% ^
  --aircraft=c172p ^
  --airport=LTAC ^
  --timeofday=noon ^
  --disable-ai-traffic ^
  --disable-real-weather-fetch ^
  --enable-terrasync
