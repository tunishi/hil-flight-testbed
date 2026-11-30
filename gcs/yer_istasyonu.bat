@echo off
REM Kendi yer istasyonumuz (gcs/app.py). Cift tikla.
REM Ucus sekmesinden "Ucusu baslat": FlightGear + QGC acilir ve dizilir, ucus baslar
REM (HIL'de kart takili olmali). Ayrinti gcs\README.md.
REM demo_view.py / live_view.py acikken acma: ayni UDP 5600'u dinlerler.
cd /d "%~dp0.."
python gcs\app.py
if errorlevel 1 pause
