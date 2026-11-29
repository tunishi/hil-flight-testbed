@echo off
REM Kendi yer istasyonumuz (gcs/app.py). Cift tikla.
REM FlightGear'i pencereden acabilir (Senaryolar > FlightGear'i ac) ya da
REM flightgear\start_hil_havada.bat --ucak rascal110 ile once acabilirsin.
REM demo_view.py / live_view.py acikken acma: ayni UDP 5600'u dinlerler.
cd /d "%~dp0.."
python gcs\app.py
if errorlevel 1 pause
