"""
Gimbal (fiziksel sensör katmanı ön denemesi, 2026-11-19) grafikleri. Hepsi
kayıtlı koşulardan; çıktı docs/rapor_sekiller/ (rapor_grafikleri.py ile aynı
üslup). Sayılar ekrana da yazılır.

  gimbal_ucus.png  : gerçek Rascal SIL uçuşu sırasında uçağın tutumu ve gimbal
                     üstündeki MPU6050'nin ölçtüğü tutum (+30° dönüş yakın planı)
  gimbal_olcum.png : deneme sinüsünde aynı hareket, yalnız ivmeölçerle ve
                     tamamlayıcı filtreyle ölçülmüş — servo sarsıntısının
                     ivmeölçeri neden bozduğu

Gimbal sayısı "en iyi gecikmeyle hizalanmış" hata: komut ile ölçüm arasındaki
gecikme ayrıca verilir, hata o kaydırmadan sonra hesaplanır.

Kullanım: python analysis/gimbal_grafikleri.py
"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "docs", "rapor_sekiller")
TRUE_C, EST_C, CMD_C, TGT_C, INK, GRID = "#2a78d6", "#eb6834", "#1baf7a", "#6b6b66", "#1a1a19", "#e6e5e0"
plt.rcParams.update({"font.family": "Times New Roman", "font.size": 11, "axes.edgecolor": TGT_C,
                     "axes.labelcolor": INK, "xtick.color": TGT_C, "ytick.color": TGT_C,
                     "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
                     "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True,
                     "legend.frameon": False})

UCUS = "data/gimbal/taklit_20261119_172600.csv"     # uçuş: data/sil/sil_seed42_20261119_172926
DENEME = "data/gimbal/taklit_20261119_172210.csv"   # --deneme sinüsü, 60 s


def load(rel):
    d = pd.read_csv(os.path.join(ROOT, rel), comment="#")
    last = d.index[d.sim_t.diff() != 0].max()      # uçuş bitince sim_t donar
    return d.loc[:last].reset_index(drop=True)


def aligned_err(sim, meas, max_lag=80):
    lag = min(range(max_lag), key=lambda k: np.mean((meas[k:] - sim[:len(sim) - k]) ** 2))
    e = meas[lag:] - sim[:len(sim) - lag]
    return lag * 10, np.sqrt(np.mean(e ** 2)), np.abs(e).max()


def fig_ucus():
    d = load(UCUS)
    t = d.sim_t.values
    fig, ax = plt.subplots(3, 1, figsize=(7.2, 6.4), constrained_layout=True,
                           gridspec_kw={"height_ratios": [1, 1, 1.15]})
    for i, lab in enumerate(["roll", "pitch"]):
        ax[i].plot(t, d[f"sim_{lab}"], color=TRUE_C, lw=1.4, label="uçak (FlightGear)")
        ax[i].plot(t, d[f"cf_{lab}"], color=EST_C, lw=1.1, label="gimbal üstündeki IMU")
        ax[i].set_ylabel(f"{lab} (°)")
        lag, rms, mx = aligned_err(d[f"sim_{lab}"].values, d[f"cf_{lab}"].values)
        print(f"uçuş {lab}: gecikme {lag} ms, RMS {rms:.2f}°, en büyük {mx:.1f}°")
    ax[0].legend(loc="upper left", ncol=2, fontsize=9.5)
    ax[1].set_xlabel("simülasyon zamanı (s)")
    ax[0].axvspan(97, 112, color=GRID, alpha=0.6, lw=0)
    w = (t > 97) & (t < 112)
    ax[2].plot(t[w], d.sim_roll[w], color=TRUE_C, lw=1.6, label="uçak roll")
    ax[2].plot(t[w], d.cf_roll[w], color=EST_C, lw=1.3, label="IMU roll (filtreli)")
    ax[2].plot(t[w], d.olc_roll[w], color=TGT_C, lw=0.6, alpha=0.6, label="IMU roll (yalnız ivmeölçer)")
    ax[2].set_xlabel("simülasyon zamanı (s) — +30° heading dönüşü")
    ax[2].set_ylabel("roll (°)")
    ax[2].legend(loc="upper right", fontsize=9)
    fig.savefig(os.path.join(OUT, "gimbal_ucus.png"), dpi=200)
    plt.close(fig)
    print(f"uçuş: {len(d)} örnek, kırpılan {int(d.kirpildi.sum())}")


def fig_olcum():
    d = load(DENEME)
    t = d.sim_t.values
    w = (t > 20) & (t < 50)
    fig, ax = plt.subplots(2, 1, figsize=(7.2, 4.6), sharex=True, constrained_layout=True)
    for i, lab in enumerate(["roll", "pitch"]):
        ax[i].plot(t[w], d[f"olc_{lab}"][w], color=TGT_C, lw=0.6, alpha=0.7, label="yalnız ivmeölçer")
        ax[i].plot(t[w], d[f"sim_{lab}"][w], color=TRUE_C, lw=1.5, label="komut")
        ax[i].plot(t[w], d[f"cf_{lab}"][w], color=EST_C, lw=1.2, label="tamamlayıcı filtre")
        ax[i].set_ylabel(f"{lab} (°)")
        for name, col in (("yalnız ivme", "olc"), ("filtre", "cf")):
            lag, rms, mx = aligned_err(d[f"sim_{lab}"].values, d[f"{col}_{lab}"].values)
            print(f"deneme {lab} {name}: gecikme {lag} ms, RMS {rms:.2f}°, en büyük {mx:.1f}°")
    ax[0].legend(loc="upper right", ncol=3, fontsize=9)
    ax[1].set_xlabel("zaman (s)")
    fig.savefig(os.path.join(OUT, "gimbal_olcum.png"), dpi=200)
    plt.close(fig)


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    fig_ucus()
    fig_olcum()
    print(f"çıktı: {OUT}")
