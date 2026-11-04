"""
Ara rapor grafikleri: hepsi kayıtlı uçuşlardan üretilir (uydurma veri yok,
DESIGN.md). Çıktı docs/rapor_sekiller/.

Gerçek irtifa = hatasız basınçtan basınç irtifası (baro_true_pa): otopilotun
hedefi de basınç irtifası. alt_true MSL'dir; arada QNH farkı var, karşılaştırmaya
konmaz. Sayılar ekrana da yazılır, raporun tabloları buradan alınır.

Kullanım: python analysis/rapor_grafikleri.py
"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "docs", "rapor_sekiller")
TRUE_C, EST_C, CMD_C, TGT_C, INK, GRID = "#2a78d6", "#eb6834", "#1baf7a", "#6b6b66", "#1a1a19", "#e6e5e0"
DOWN_C, ALIGN_C = "#d62828", "#eda100"

plt.rcParams.update({"font.family": "Times New Roman", "font.size": 11, "axes.edgecolor": TGT_C,
                     "axes.labelcolor": INK, "xtick.color": TGT_C, "ytick.color": TGT_C,
                     "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
                     "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True,
                     "legend.frameon": False})


def load(rel):
    lines = open(os.path.join(ROOT, rel), encoding="utf-8").read().splitlines()
    body = [x for x in lines if not x.startswith("#")]
    cols = body[0].split(",")
    a = np.genfromtxt(body[1:], delimiter=",")
    c = {k: a[:, i] for i, k in enumerate(cols)}
    c["alt"] = (1.0 - (c["baro_true_pa"] / 101325.0) ** 0.190263) / 2.25577e-5
    return c


def unwrap_near(deg, ref):
    """Açıyı ref'e en yakın tura getirir."""
    return ref + (deg - ref + 180.0) % 360.0 - 180.0


def step_metrics(c):
    t, tg, alt = c["t_wall"], c["tgt_alt"], c["alt"]
    i = [k for k in np.flatnonzero(np.diff(tg) > 40) if t[k] > 10][0]
    m = (t > t[i]) & (t < t[i] + 58)
    s = (alt[m] - alt[i]) / (tg[i + 1] - alt[i])
    tm = t[m]
    out = np.flatnonzero(np.abs(s - 1) > 0.05)
    last = t > t[-1] - 30
    res = {"yukselme_s": tm[np.argmax(s >= 0.9)] - tm[np.argmax(s >= 0.1)], "asim_yuzde": (s.max() - 1) * 100,
           "asim_m": (s.max() - 1) * (tg[i + 1] - alt[i]), "oturma_s": tm[out[-1]] - t[i],
           "irtifa_rms_m": np.sqrt(np.mean((alt[last] - tg[last]) ** 2)),
           "hiz_rms": np.sqrt(np.mean((c["airspeed"][last] - c["tgt_spd"][last]) ** 2))}
    return res


def architecture():
    fig, ax = plt.subplots(figsize=(7.2, 4.5))
    ax.set_xlim(0, 100)
    ax.set_ylim(-1.5, 62)
    ax.axis("off")

    def box(x, y, w, h, title, lines, fc):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.4,rounding_size=1.2", fc=fc, ec=TGT_C, lw=1))
        ax.text(x + w / 2, y + h - 2.5, title, ha="center", va="top", fontweight="bold", fontsize=10.5, color=INK)
        ax.text(x + w / 2, y + h - 6.5, lines, ha="center", va="top", fontsize=9, color=INK, linespacing=1.25)

    def arrow(a, b, text=None, tx=None, rad=0.0):
        ax.add_patch(FancyArrowPatch(a, b, arrowstyle="-|>", mutation_scale=11, lw=1.2, color=TGT_C,
                                     connectionstyle=f"arc3,rad={rad}"))
        if text:
            ax.text(*tx, text, fontsize=8.5, color=INK, ha="center", va="center")

    box(2, 42, 40, 18, "FlightGear + JSBSim", "uçuş dinamiği, 3B görsel\n(c172p, Esenboğa üstü)", "#e8f0fb")
    box(2, 16, 40, 20, "Köprü katmanı (Python, PC)", "gövde eksenli kinematik dönüşüm\nsensör hata modelleri, arıza enjeksiyonu\nsenaryo, kayıt, MAVLink üretimi", "#f3f3f0")
    box(58, 16, 40, 20, "STM32F411 kartı (96 MHz)", "kestirim: tamamlayıcı filtre\nkontrol: kaskad PID\nC çekirdeği, double yok, FPU", "#fdeee6")
    box(2, 0, 19, 10, "QGroundControl", "harita, ufuk", "#e9f7f1")
    box(23, 0, 19, 10, "Canlı grafik", "PyQt6, pyqtgraph", "#e9f7f1")
    arrow((16, 42), (16, 36.6), "temiz durum\nUDP 100 Hz", (7.5, 39.3))
    arrow((30, 36.6), (30, 42), "aktüatör\nkomutu, UDP", (38.5, 39.3))
    arrow((42.6, 29), (57.4, 29), "sensör paketi (ICD)", (50, 31.3))
    arrow((57.4, 22), (42.6, 22), "aktüatör + telemetri", (50, 19.8))
    arrow((11, 15.4), (11, 10.6), "MAVLink, UDP", (21, 13))
    arrow((32, 15.4), (32, 10.6), "UDP 5600", (39, 13))
    ax.text(50, 25.6, "USB CDC", fontsize=8.5, color=TGT_C, ha="center")
    fig.tight_layout(pad=0.2)
    fig.savefig(os.path.join(OUT, "mimari.png"), dpi=200)
    plt.close(fig)


def step_figure():
    c = load("data/hil/hil_seed42_20261026_171043.csv")
    t = c["t_wall"]
    print("HIL 171043", {k: round(float(v), 2) for k, v in step_metrics(c).items()})
    ref = np.degrees(c["tgt_hdg"])
    fig, ax = plt.subplots(3, 1, figsize=(7.2, 6.2), sharex=True, constrained_layout=True)
    m = t > 6
    ax[0].plot(t[m], c["tgt_alt"][m], color=TGT_C, lw=1.4, ls=(0, (4, 3)), label="hedef")
    ax[0].plot(t, c["alt"], color=TRUE_C, lw=1.8, label="gerçek")
    ax[0].plot(t, c["est_alt"], color=EST_C, lw=1.1, label="kartın kestirimi")
    ax[0].set_ylabel("irtifa [m]")
    ax[0].legend(loc="lower right", ncol=3)
    ax[1].plot(t[m], ref[m], color=TGT_C, lw=1.4, ls=(0, (4, 3)))
    ax[1].plot(t, unwrap_near(c["heading"], ref), color=TRUE_C, lw=1.8)
    ax[1].plot(t, unwrap_near(np.degrees(c["est_yaw"]), ref), color=EST_C, lw=1.1)
    ax[1].set_ylabel("heading [°]")
    ax[2].plot(t[m], c["tgt_spd"][m], color=TGT_C, lw=1.4, ls=(0, (4, 3)))
    ax[2].plot(t, c["airspeed"], color=TRUE_C, lw=1.8)
    ax[2].plot(t, c["est_airspeed"], color=EST_C, lw=1.1)
    ax[2].set_ylabel("hava hızı [m/s]")
    ax[2].set_xlabel("zaman [s]")
    ax[2].set_ylim(40, 56)
    fig.savefig(os.path.join(OUT, "hil_adim.png"), dpi=200)
    plt.close(fig)


def card_loss_figure():
    c = load("data/hil/hil_seed42_20261104_155255.csv")
    t = c["t_wall"]
    link = c["link"]
    ref = np.degrees(c["tgt_hdg"])
    fig, ax = plt.subplots(4, 1, figsize=(7.2, 6.5), sharex=True, constrained_layout=True)
    alpha = {0: (DOWN_C, 0.18, "kart kopuk (kumanda tezgâhta)"), 2: (ALIGN_C, 0.25, "kart geri geldi, filtre hizalanıyor")}
    for x in ax:
        for state, (col, al, name) in alpha.items():
            on = link == state
            on[t < 10] = False
            if on.any():
                x.axvspan(t[on][0], t[on][-1], color=col, alpha=al, lw=0, label=name)
    m = t > 6
    ax[0].plot(t[m], c["tgt_alt"][m], color=TGT_C, lw=1.4, ls=(0, (4, 3)), label="hedef")
    ax[0].plot(t, c["alt"], color=TRUE_C, lw=1.8, label="gerçek")
    ax[0].plot(t, c["est_alt"], color=EST_C, lw=1.1, label="kartın kestirimi")
    ax[0].set_ylabel("irtifa [m]")
    ax[0].legend(loc="lower right", ncol=1, fontsize=9.5)
    ax[1].plot(t, c["roll"], color=TRUE_C, lw=1.8)
    ax[1].plot(t, np.where(c["card_ok"] >= 0, np.degrees(c["est_roll"]), np.nan), color=EST_C, lw=1.1)
    ax[1].set_ylabel("yatış [°]")
    ax[2].plot(t[m], ref[m], color=TGT_C, lw=1.4, ls=(0, (4, 3)))
    ax[2].plot(t, unwrap_near(c["heading"], ref), color=TRUE_C, lw=1.8)
    ax[2].set_ylabel("heading [°]")
    ax[3].plot(t, c["thr"], color=CMD_C, lw=1.3, label="gaz")
    ax[3].plot(t, c["ail"], color=TGT_C, lw=0.9, label="aileron")
    ax[3].set_ylabel("kumanda")
    ax[3].legend(handles=ax[3].get_lines(), loc="lower right", ncol=2, fontsize=9.5)
    ax[3].set_xlabel("zaman [s]")
    fig.savefig(os.path.join(OUT, "kart_kaybi.png"), dpi=200)
    plt.close(fig)


def latency_figure():
    c = load("data/hil/hil_seed42_20261026_171043.csv")
    r = c["rtt_ms"][c["rtt_ms"] >= 0]
    z = c["card_compute_us"][c["card_compute_us"] >= 0]
    print(f"RTT medyan {np.median(r):.2f} p99 {np.percentile(r, 99):.2f} max {r.max():.2f} ms, n={len(r)}; "
          f"kart hesap medyan {np.median(z):.1f} p99 {np.percentile(z, 99):.1f} max {z.max():.1f} us")
    fig, ax = plt.subplots(1, 2, figsize=(7.2, 2.6), constrained_layout=True)
    ax[0].hist(r, bins=60, color=TRUE_C, edgecolor="white", linewidth=0.4, log=True)
    ax[0].set_xlabel("gidiş-dönüş [ms]")
    ax[0].set_ylabel("tik sayısı (log)")
    ax[1].hist(z, bins=60, color=EST_C, edgecolor="white", linewidth=0.4, log=True)
    ax[1].set_xlabel("kartta hesap [µs]")
    fig.savefig(os.path.join(OUT, "gecikme.png"), dpi=200)
    plt.close(fig)


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    architecture()
    step_figure()
    card_loss_figure()
    latency_figure()
    print("cikti:", OUT)
