"""
bridge/transform doğrulaması — canlı FlightGear verisiyle.

FlightGear'dan durumu alır, bridge/transform ile ideal ivmeölçer okumasını
(özgül ivme) hesaplar ve JSBSim'in kendi hesapladığı pilot yük faktörüyle
(n_pilot_*) eksen eksen karşılaştırır. Uçağı hareketlendirmek için küçük bir
kumanda dizisi yollar (aileron ve elevator darbeleri), böylece düz uçuşun
yanında yatış ve yunuslama sırasında da karşılaştırma olur.

Önce: flightgear/start_hil_havada.bat (FlightGear havada, 100 Hz çıkış).
Kullanım: python bridge/tools/transform_check.py [--sure 40] [--kumanda-yok]

Çıktı: data/fg/ altına ham durum + hesaplanan değerler (CSV) ve grafik (PNG).
"""
import argparse
import csv
import os
import sys
import time
from datetime import datetime

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)

from bridge.fg_link import FIELDS, FgLink  # noqa: E402
from bridge.transform import G0, truth_from_fg  # noqa: E402

DATA_DIR = os.path.join(REPO, "data", "fg")

# (başlangıç s, aileron, elevator) — küçük darbeler; işaretten bağımsız olarak
# uçağı her iki yöne de oynatır, 5000 ft'ten düşmeye zaman kalmaz.
SCRIPT = [
    (0.0, 0.0, 0.0),
    (5.0, 0.25, 0.0),
    (8.0, -0.25, 0.0),
    (14.0, 0.25, 0.0),
    (17.0, 0.0, 0.0),
    (22.0, 0.0, -0.15),
    (24.0, 0.0, 0.15),
    (26.0, 0.0, 0.0),
]


def command_at(t):
    cmd = SCRIPT[0][1:]
    for t0, ail, ele in SCRIPT:
        if t >= t0:
            cmd = (ail, ele)
    return cmd


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sure", type=float, default=40.0, help="kayit suresi [s]")
    ap.add_argument("--kumanda-yok", action="store_true", help="kumanda yollama, sadece dinle")
    args = ap.parse_args()

    rows = []
    with FgLink() as fg:
        print("FlightGear bekleniyor (UDP 5500)...")
        t_wait = time.perf_counter()
        while fg.latest() is None:
            if time.perf_counter() - t_wait > 10:
                sys.exit("10 s icinde durum gelmedi. start_hil_havada.bat calisiyor mu?")
            time.sleep(0.01)
        print(f"Akis geldi. {args.sure:.0f} s kayit...")

        t0 = time.perf_counter()
        last_t_sim = None
        while (now := time.perf_counter() - t0) < args.sure:
            ail, ele = (0.0, 0.0) if args.kumanda_yok else command_at(now)
            fg.send_controls(ail, ele, 0.0, 0.0)
            st = fg.latest()
            if st is None or st["t_sim"] == last_t_sim:
                time.sleep(0.002)
                continue
            last_t_sim = st["t_sim"]
            tr = truth_from_fg(st)
            rows.append([now, ail, ele] + [st[k] for k in FIELDS]
                        + list(tr.accel) + list(tr.gyro) + [tr.baro_pa, tr.pitot_pa])
        fg.send_controls(0.0, 0.0, 0.0, 0.0)
        dropped, bad = fg.dropped, fg.bad_lines

    a = np.array(rows)
    n = len(a)
    col = {k: i for i, k in enumerate(["t_wall", "cmd_ail", "cmd_ele"] + FIELDS
                                       + ["f_x", "f_y", "f_z", "p", "q", "r", "baro_pa", "pitot_pa"])}
    t = a[:, col["t_sim"]] - a[0, col["t_sim"]]
    f_g = a[:, [col["f_x"], col["f_y"], col["f_z"]]] / G0
    n_p = a[:, [col["n_pilot_x"], col["n_pilot_y"], col["n_pilot_z"]]]
    rate = (n - 1) / t[-1] if t[-1] > 0 else 0

    print(f"\n{n} farkli durum, {t[-1]:.1f} s simulasyon zamani, ortalama {rate:.1f} Hz")
    print(f"kuyrukta atlanan satir {dropped}, bozuk satir {bad}")
    print("eksen   bizim f/g ort   JSBSim n ort   fark RMS [g]   fark max [g]")
    for i, ax_name in enumerate("xyz"):
        d = f_g[:, i] - n_p[:, i]
        print(f"  {ax_name}      {f_g[:, i].mean():+8.4f}      {n_p[:, i].mean():+8.4f}"
              f"      {np.sqrt(np.mean(d ** 2)):8.4f}      {np.abs(d).max():8.4f}")

    os.makedirs(DATA_DIR, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    base = os.path.join(DATA_DIR, f"transform_check_{stamp}")
    with open(base + ".csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(list(col))
        w.writerows(rows)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(5, 1, figsize=(12, 13), sharex=True)
    for i, name in enumerate(["x (ileri)", "y (sag kanat)", "z (asagi)"]):
        ax[i].plot(t, n_p[:, i], color="#c05621", lw=2.2, alpha=0.6, label="JSBSim n_pilot (referans)")
        ax[i].plot(t, f_g[:, i], color="#2b6cb0", lw=1.0, label="bridge/transform (bizim)")
        ax[i].set_ylabel(f"f_{name[0]} / g")
        ax[i].set_title(f"ozgul ivme, govde {name}")
        ax[i].legend(loc="upper right")
        ax[i].grid(alpha=0.3)
    ax[3].plot(t, a[:, col["roll_deg"]], label="roll")
    ax[3].plot(t, a[:, col["pitch_deg"]], label="pitch")
    ax[3].set_ylabel("derece")
    ax[3].set_title("tutum (FlightGear)")
    ax[3].legend(loc="upper right")
    ax[3].grid(alpha=0.3)
    ax[4].plot(t, a[:, col["cmd_ail"]], label="aileron komutu")
    ax[4].plot(t, a[:, col["cmd_ele"]], label="elevator komutu")
    ax[4].set_xlabel("simulasyon zamani [s]")
    ax[4].set_title("yollanan kumanda")
    ax[4].legend(loc="upper right")
    ax[4].grid(alpha=0.3)
    fig.suptitle(f"bridge/transform dogrulamasi — {datetime.now().strftime('%Y-%m-%d %H:%M')}, "
                 f"{n} durum, {rate:.0f} Hz")
    fig.tight_layout()
    fig.savefig(base + ".png", dpi=120)
    print(f"kayit: {os.path.relpath(base, REPO)}.csv / .png")


if __name__ == "__main__":
    main()
