"""
SIL–HIL eşdeğerlik testi: kart, PC'deki DLL ile aynı çıktıyı veriyor mu?

Karar 5'in iddiası "SIL ve HIL aynı kaynağı koşar". Bu betik onu doğrudan
sınar: kayıtlı bir SIL uçuşunun (data/sil/*.csv) ham sensör akışını ve
hedeflerini
  - karta, ICD üzerinden kilitli adımla (her cevap beklenir, zaman baskısı yok)
  - PC'deki otopilot DLL'ine (autopilot/sil.py)
aynı sırayla verir ve iki tarafın kumandalarını ve kestirimini tik tik
karşılaştırır. FlightGear gerekmez.

Bit bit aynılık beklenmez: kart ARM newlib'in sinf/atan2f'ini ve FMA (a*b+c
tek komut, tek yuvarlama) kullanır, PC x86 libm'ini ve ayrı çarpma+toplamayı.
Fark float yuvarlama mertebesinde başlar; filtre ve kontrol kararlı olduğu
için büyümemeli. Büyüyorsa kodda platforma bağlı bir davranış var demektir.

Ek olarak DLL'in bu koşusu kayıttaki kestirimle karşılaştırılır: aynı akış
aynı DLL'den aynı sonucu vermeli (Karar 11, replay). Kayıt eski bir kodla
alındıysa burada fark görünür; o durumda yalnız kart–DLL karşılaştırması
anlamlıdır.

Kart otopilot firmware'iyle yüklenmiş olmalı (pio run -t upload; loopback
değil). Kart koşu başında seq 0 görünce kendini sıfırlar.

Kullanım:
  python firmware/tools/hil_parity.py                       # en son SIL kaydı
  python firmware/tools/hil_parity.py data/sil/sil_seed42_20261023_162134.csv
Çıktı: data/hil/parity_<kayıt adı>.png + özet.
"""
import argparse
import glob
import math
import os
import sys
import time

import numpy as np
import pandas as pd

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)

import aircraft  # noqa: E402
import icd  # noqa: E402
from autopilot.sil import Autopilot, sensors_from_icd  # noqa: E402
from bridge.mcu_link import McuLink  # noqa: E402

DT = 0.01
TIMEOUT_S = 0.5  # kilitli adım: zaman baskısı yok, yalnız kopukluğu yakalamak için
MCU_HZ = 96_000_000

CTL = ["aileron", "elevator", "rudder", "throttle"]
EST = ["roll", "pitch", "yaw", "alt", "vz", "airspeed"]
LOG_EST = {"roll": "est_roll", "pitch": "est_pitch", "yaw": "est_yaw",
           "alt": "est_alt", "vz": "est_vz", "airspeed": "est_airspeed"}


def sensor_from_row(r, seq):
    return icd.Sensor(
        seq=seq, t_us=int(r.imu_t_us),
        imu_t_us=int(r.imu_t_us), mag_t_us=int(r.mag_t_us), baro_t_us=int(r.baro_t_us),
        pitot_t_us=int(r.pitot_t_us), gps_t_us=int(r.gps_t_us),
        gyro=(r.p_meas, r.q_meas, r.r_meas), accel=(r.ax_meas, r.ay_meas, r.az_meas),
        mag=(r.mx_meas, r.my_meas, r.mz_meas), baro_pa=r.baro_meas_pa, pitot_pa=r.pitot_meas_pa,
        gps_lat_e7=int(round(r.lat_meas * 1e7)), gps_lon_e7=int(round(r.lon_meas * 1e7)),
        gps_alt_m=r.alt_gps, gps_vel_ned=(0.0, 0.0, 0.0), valid=int(r.valid), gps_fix=3)


def angle_diff(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi


def main():
    ap_ = argparse.ArgumentParser()
    ap_.add_argument("kayit", nargs="?", help="SIL kaydı (CSV); verilmezse data/sil/ altındaki en sonuncusu")
    ap_.add_argument("--port")
    ap_.add_argument("-n", type=int, default=0, help="yalnız ilk n tik (0 = hepsi)")
    args = ap_.parse_args()

    path = args.kayit or max(glob.glob(os.path.join(REPO, "data", "sil", "sil_seed*.csv")), key=os.path.getmtime)
    d = pd.read_csv(path, comment="#")
    if args.n:
        d = d.iloc[:args.n]
    print(f"kayit: {os.path.relpath(path, REPO)}  ({len(d)} tik)")

    # DLL kaydın uçağıyla (başlıktaki ucak=; yoksa 2026-11 öncesi = c172p) açılır;
    # kart da aynı uçakla derlenmiş olmalı (firmware/platformio.ini custom_aircraft).
    with open(path, encoding="utf-8") as f:
        header = f.readline()
    ucak = header.split("ucak=")[1].split()[0] if "ucak=" in header else "c172p"
    print(f"ucak: {ucak}")
    dll = Autopilot(aircraft.load(ucak).ap_config())
    card, dllv = [], []
    comp_us = []
    lost = 0
    prev_tgt = (0.0, 0.0, 0.0, 0)
    prev_ctl = (0.0, 0.0, 0.0, 0.0)
    with McuLink(args.port) as link:
        print(f"kart: {link.port}")
        t_start = time.perf_counter()
        for k, r in enumerate(d.itertuples(index=False)):
            # sil_fly hedefleri adımdan SONRA ayarlar: k. satırın hedefi k+1. adımda
            # geçerlidir. Burada da k. adımdan önce (k-1). satırın hedefi verilir.
            # ctl0: o tikte uçağa giden kumanda = önceki satırın ail/ele/rud/thr'si
            # (devreye girişte integral önyüklemesi; sil_fly ile aynı sıra).
            cmd = icd.Command(alt=prev_tgt[0], heading=prev_tgt[1], airspeed=prev_tgt[2],
                              ctl0=prev_ctl, engaged=prev_tgt[3])
            dll.set_targets(cmd.alt, cmd.heading, cmd.airspeed, engaged=bool(cmd.engaged), ctl0=cmd.ctl0)
            m = sensor_from_row(r, k)

            act, _ = link.exchange_frame(icd.encode(cmd) + icd.encode(m), k, TIMEOUT_S)
            tm = link.wait_telemetry(k, time.perf_counter() + TIMEOUT_S) if act is not None else None
            if act is None or tm is None:
                lost += 1
                card.append([math.nan] * (len(CTL) + len(EST)))
            else:
                card.append([act.aileron, act.elevator, act.rudder, act.throttle,
                             tm.roll, tm.pitch, tm.yaw, tm.alt, tm.vz, tm.airspeed])
                comp_us.append(act.compute_cyc / MCU_HZ * 1e6)

            o = dll.step(sensors_from_icd(m), DT)
            e = o.est
            dllv.append([o.aileron, o.elevator, o.rudder, o.throttle,
                         e.roll, e.pitch, e.yaw, e.alt, e.vz, e.airspeed])

            prev_tgt = (float(r.tgt_alt), float(r.tgt_hdg), float(r.tgt_spd), int(r.engaged))
            prev_ctl = (float(r.ail), float(r.ele), float(r.rud), float(r.thr))
            if k % 2000 == 0:
                print(f"  {k}/{len(d)}")
        wall = time.perf_counter() - t_start

    card, dllv = np.array(card), np.array(dllv)
    cu = np.array(comp_us)
    print(f"\n{len(d)} tik {wall:.1f} s'de, kayip {lost}")
    if len(cu):
        print(f"kart hesap (cerceve tamam -> aktuator hazir): medyan {np.median(cu):.1f} / "
              f"p99 {np.percentile(cu, 99):.1f} / max {cu.max():.1f} us")

    names = CTL + EST
    diff = card - dllv
    i_yaw = names.index("yaw")
    diff[:, i_yaw] = angle_diff(card[:, i_yaw], dllv[:, i_yaw])
    print("\nkart - DLL farki (max |fark|):")
    for j, n in enumerate(names):
        col = np.abs(diff[:, j])
        unit = "°" if n in ("roll", "pitch", "yaw") else ""
        scale = 180 / math.pi if unit else 1.0
        exact = np.mean(col == 0) * 100
        print(f"  {n:9s} max {np.nanmax(col) * scale:.3g}{unit}   bit bit ayni: %{exact:.1f}")

    # DLL replay == kayıt (Karar 11)
    rep = []
    for n in EST:
        a = dllv[:, names.index(n)]
        b = d[LOG_EST[n]].to_numpy()
        x = angle_diff(a, b) if n == "yaw" else a - b
        rep.append(np.nanmax(np.abs(x)))
    print("\nDLL replay - kayittaki kestirim (max |fark|): "
          + ", ".join(f"{n} {v:.3g}" for n, v in zip(EST, rep)))

    plot(d, card, dllv, diff, names, cu, path)


def plot(d, card, dllv, diff, names, cu, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = np.arange(len(d)) * 0.01
    fig, ax = plt.subplots(4, 1, figsize=(12, 13), sharex=False)
    x = ax[0]
    x.plot(t, np.degrees(dllv[:, names.index("pitch")]), lw=2.2, color="#c05621", label="DLL (PC)")
    x.plot(t, np.degrees(card[:, names.index("pitch")]), lw=1.0, color="#2b6cb0", label="kart")
    x.set_ylabel("pitch kestirimi [°]")
    x.set_title("Ayni sensor akisi: kart ve PC")
    x.legend()
    x = ax[1]
    for n, col in (("roll", "#2b6cb0"), ("pitch", "#c53030"), ("yaw", "#805ad5")):
        x.semilogy(t, np.abs(np.degrees(diff[:, names.index(n)])) + 1e-9, lw=0.8, color=col, label=n)
    x.set_ylabel("|kart - DLL| [°]")
    x.set_title("Tutum kestirimi farki (1e-9 = bit bit ayni)")
    x.legend()
    x = ax[2]
    for n, col in (("aileron", "#2b6cb0"), ("elevator", "#c53030"), ("rudder", "#805ad5"), ("throttle", "#2f855a")):
        x.semilogy(t, np.abs(diff[:, names.index(n)]) + 1e-9, lw=0.8, color=col, label=n)
    x.set_ylabel("|kart - DLL|")
    x.set_xlabel("zaman [s]")
    x.set_title("Kumanda farki")
    x.legend()
    x = ax[3]
    if len(cu):
        x.hist(cu, bins=80, color="#2b6cb0")
        x.set_yscale("log")
    x.set_xlabel("kart hesap suresi [µs] (cerceve tamam -> aktuator hazir, ap_step dahil)")
    x.set_title("Kartta otopilot adimi")
    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()
    out_dir = os.path.join(REPO, "data", "hil")
    os.makedirs(out_dir, exist_ok=True)
    png = os.path.join(out_dir, "parity_" + os.path.splitext(os.path.basename(path))[0] + ".png")
    fig.savefig(png, dpi=100)
    print(f"grafik: {os.path.relpath(png, REPO)}")


if __name__ == "__main__":
    main()
