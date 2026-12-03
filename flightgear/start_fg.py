"""
FlightGear'ı HIL köprüsü için LTAC (Ankara Esenboğa) üstünde, havada açar.

Uçağa bağlı olanlar (uçak adı, açılış hızı ve irtifası, eklenti uçak dizini)
aircraft/<ad>.yaml'dan; konum, hava ve protokoller uçaktan bağımsız, burada.
Gerekçeler start_hil_havada.bat'ta (konum, sabit hava, TerraSync kapalı).

Kullanım:
  python flightgear/start_fg.py                 # c172p
  python flightgear/start_fg.py --ucak rascal110
  python flightgear/start_fg.py --ucak rascal110 --yazdir   # yalnız komutu göster
"""
import argparse
import os
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, REPO)

import aircraft  # noqa: E402

FGFS = r"C:\Program Files\FlightGear 2024.1\bin\fgfs.exe"
LAT, LON, HEADING = 40.1281, 32.9951, 90


def command(ac):
    fg = ac.fg
    cmd = [FGFS, f"--aircraft={fg['aircraft']}"]
    if fg.get("aircraft_dir"):
        # yaml'da %USERPROFILE% gibi ortam değişkenleri kullanılabilir
        cmd.append(f"--fg-aircraft={os.path.expandvars(fg['aircraft_dir'])}")
    cmd += [
        f"--lat={LAT}", f"--lon={LON}",
        f"--altitude={fg['altitude_ft']}", f"--vc={fg['vc_kt']}", f"--heading={HEADING}",
        "--in-air", "--timeofday=noon",
        "--disable-ai-traffic", "--disable-real-weather-fetch",
        "--metar=LTAC 261200Z 00000KT 9999 SKC 09/M03 Q1013",
        "--disable-terrasync",
        "--telnet=5500",
        "--generic=socket,out,100,127.0.0.1,5500,udp,hil_sensor_out",
        "--generic=socket,in,100,,5501,udp,hil_ctrl_in",
    ]
    # Uçağa özel özellikler (ör. kamera); uçağın set dosyasından sonra uygulanır.
    cmd += [f"--prop:{k}={v}" for k, v in (fg.get("props") or {}).items()]
    # Takip kamerasıyla aç. Görünüm ayarlarından SONRA: Rascal'da önce verilince
    # iç görünümle açılıyordu (2026-11-08).
    cmd += ["--prop:/sim/current-view/view-number=2", "--prop:/sim/current-view/view-number-raw=2"]
    return cmd


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--ucak", default=aircraft.DEFAULT, choices=aircraft.names())
    p.add_argument("--yazdir", action="store_true", help="yalniz komutu yazdir, acma")
    args = p.parse_args()
    ac = aircraft.load(args.ucak)
    cmd = command(ac)
    if args.yazdir:
        print(subprocess.list2cmdline(cmd))
        return
    if not os.path.exists(FGFS):
        raise SystemExit(f"HATA: fgfs.exe bulunamadi: {FGFS}")
    print(f"FlightGear aciliyor: {ac.name}, {ac.fg['altitude_ft']} ft, {ac.fg['vc_kt']} kt")
    subprocess.run(cmd)


if __name__ == "__main__":
    main()
