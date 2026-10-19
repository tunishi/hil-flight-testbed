"""
Sensör modelinin Allan sapması — model verilen parametreleri geri veriyor mu?

SensorSuite'i masada duran bir sensör gibi (gyro 0, accel -g) uzun süre
koşturur ve gyro/accel çıktısının Allan sapmasını, params.yaml'daki
parametrelerden beklenen teorik doğrularla birlikte çizer. Model doğruysa
eğri -1/2 kolunda N doğrusuna, +1/2 kolunda K doğrusuna oturur.

İleride aynı grafiğe gerçek MPU6050'nin masada kaydedilmiş verisi eklenecek;
parametreler o ölçümden okunup params.yaml güncellenecek.

Kullanım: python bridge/tools/sensor_allan.py [--saat 2] [--seed 42]
Çıktı: data/sensors/allan_model_seed<seed>_<zaman>.csv / .png
"""
import argparse
import csv
import math
import os
import sys
import time
from datetime import datetime

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)

from analysis.allan import allan_deviation  # noqa: E402
from bridge.sensors import TICK_HZ, SensorSuite  # noqa: E402
from bridge.transform import G0, Truth  # noqa: E402

DATA_DIR = os.path.join(REPO, "data", "sensors")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--saat", type=float, default=2.0, help="simule edilen duragan kayit suresi [saat]")
    ap.add_argument("--seed", type=int, default=42)
    args = ap.parse_args()

    n = int(args.saat * 3600 * TICK_HZ)
    suite = SensorSuite(args.seed)
    p = suite.params
    tr = Truth(t=0.0, gyro=np.zeros(3), accel=np.array([0.0, 0.0, -G0]), mag=np.zeros(3),
               baro_pa=95000.0, pitot_pa=0.0, lat_deg=43.5, lon_deg=7.0, alt_m=0.0,
               vel_ned=np.zeros(3), euler=np.zeros(3), airspeed=0.0)

    print(f"{args.saat:g} saat duragan sensor simule ediliyor ({n} ornek, seed {args.seed})...")
    t0 = time.perf_counter()
    gyro = np.empty((n, 3))
    accel = np.empty((n, 3))
    for k in range(n):
        m = suite.step(tr, k)
        gyro[k] = m.gyro
        accel[k] = m.accel
    print(f"  {time.perf_counter() - t0:.1f} s")

    res = {}
    for name, x in (("gyro", gyro), ("accel", accel)):
        for i, ax_name in enumerate("xyz"):
            res[f"{name}_{ax_name}"] = allan_deviation(x[:, i], TICK_HZ)

    N_g, K_g = p["gyro"]["noise_density"], p["gyro"]["rate_random_walk"]
    N_a = p["accel"]["noise_density"]

    print("\n             tau=1 s'de okunan N     params.yaml N     oran")
    for key, N in (("gyro", N_g), ("accel", N_a)):
        for ax_name in "xyz":
            taus, adev = res[f"{key}_{ax_name}"]
            i = np.argmin(abs(taus - 1.0))
            got = adev[i] * math.sqrt(taus[i])
            print(f"  {key}_{ax_name:<3}     {got:12.4e}          {N:10.4e}     {got / N:5.3f}")
    print("\n             en uzun tau'dan K       params.yaml K   (az kume: ~%30 belirsizlik)")
    for ax_name in "xyz":
        taus, adev = res[f"gyro_{ax_name}"]
        # +1/2 kolunda K'yı okumak için en uzun tau'daki değeri kullan (orada RRW baskın)
        k_est = adev[-1] / math.sqrt(taus[-1] / 3)
        print(f"  gyro_{ax_name:<3}     {k_est:12.4e}          {K_g:10.4e}   (tau={taus[-1]:.0f} s'den)")

    os.makedirs(DATA_DIR, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    base = os.path.join(DATA_DIR, f"allan_model_seed{args.seed}_{stamp}")
    with open(base + ".csv", "w", newline="") as f:
        f.write(f"# seed={args.seed} saat={args.saat} fs={TICK_HZ} kaynak=bridge/sensors (model, olcum degil)\n")
        w = csv.writer(f)
        keys = list(res)
        w.writerow(["tau_s"] + keys)
        taus = res[keys[0]][0]
        for i, tau in enumerate(taus):
            w.writerow([f"{tau:.4f}"] + [f"{res[k][1][i]:.6e}" for k in keys])

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    colors = {"x": "#2b6cb0", "y": "#2f855a", "z": "#c05621"}
    fig, ax = plt.subplots(1, 2, figsize=(14, 6))

    x = ax[0]
    for a in "xyz":
        taus, adev = res[f"gyro_{a}"]
        x.loglog(taus, np.degrees(adev), color=colors[a], lw=1.6, label=f"model, {a} ekseni")
    tt = np.logspace(-2, np.log10(taus[-1]), 100)
    x.loglog(tt, np.degrees(N_g / np.sqrt(tt)), "k--", lw=1, label=f"beyaz gurultu N={math.degrees(N_g):.4f} °/s/√Hz (egim -1/2)")
    x.loglog(tt, np.degrees(K_g * np.sqrt(tt / 3)), "k:", lw=1.3, label=f"rastgele yuruyus K={math.degrees(K_g):.4f} °/s/√s (egim +1/2)")
    x.set_xlabel("ortalama suresi tau [s]")
    x.set_ylabel("Allan sapmasi [°/s]")
    x.set_title("Jiroskop")
    x.grid(which="both", alpha=0.3)
    x.legend(fontsize=9)

    x = ax[1]
    for a in "xyz":
        taus, adev = res[f"accel_{a}"]
        x.loglog(taus, adev / G0 * 1e3, color=colors[a], lw=1.6, label=f"model, {a} ekseni")
    x.loglog(tt, N_a / np.sqrt(tt) / G0 * 1e3, "k--", lw=1, label=f"beyaz gurultu N={N_a / G0 * 1e6:.0f} µg/√Hz (egim -1/2)")
    x.set_xlabel("ortalama suresi tau [s]")
    x.set_ylabel("Allan sapmasi [mg]")
    x.set_title("Ivmeolcer (bias sabit + olcek hatasi: Allan'da gorunmez)")
    x.grid(which="both", alpha=0.3)
    x.legend(fontsize=9)

    fig.suptitle(f"Sensor hata modeli dogrulamasi — Allan sapmasi, {args.saat:g} saat duragan, "
                 f"seed {args.seed}, {TICK_HZ} Hz (parametreler: veri sayfasi varsayilani, MPU6050 olcumu bekliyor)")
    fig.tight_layout()
    fig.savefig(base + ".png", dpi=130)
    print(f"\nkayit: {os.path.relpath(base, REPO)}.csv / .png")


if __name__ == "__main__":
    main()
