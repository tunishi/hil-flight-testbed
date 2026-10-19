"""
Canlı zincir kaydından yakınlaştırılmış açıklama grafiği (sunum için).

Tam kayıtta sensör hataları sinyalin yanında görünmez: ölçüm ile gerçek
üst üste biner. Bu grafik birkaç saniyelik bir pencereye yakınlaşıp farkı
gösterir ve jiroskop hata panelinin nereden geldiğini adım adım anlatır:
  sol sütun : gerçek p ve ölçülen p (tam kayıt) -> aynı pencere yakın ->
              ikisinin farkı (hata = ölçüm - gerçek)
  sağ sütun : irtifa, ivme, hava hızı aynı pencerede yakından

Pencereler kendiliğinden seçilir (elle vermek için --t, --t-irtifa):
  jiroskop/ivme/pitot : uçağın en sakin olduğu an (gerçek p en az değişen) —
                        gürültü ve kayma ancak sinyal durgunken gözle görünür
  baro/GPS            : irtifanın en hızlı değiştiği an — gecikme ve basamaklar
                        ancak irtifa değişirken görünür

Kullanım: python bridge/tools/chain_zoom.py data/chain/<kayit>.csv [--sure 2]
Çıktı: kaydın yanına <kayit>_yakin.png
"""
import argparse
import os
import sys

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)

from bridge.tools.chain_demo import COLS, PERIOD_S, RHO0  # noqa: E402
from bridge.transform import G0  # noqa: E402
from bridge.transform.kinematics import isa_altitude  # noqa: E402

TRUE_C, MEAS_C, GPS_C = "#c05621", "#2b6cb0", "#2f855a"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--t", type=float, help="jiroskop/ivme/pitot penceresinin baslangici [s]")
    ap.add_argument("--t-irtifa", type=float, help="baro/GPS penceresinin baslangici [s]")
    ap.add_argument("--sure", type=float, default=2.0, help="yakin pencerelerin uzunlugu [s]")
    args = ap.parse_args()

    with open(args.csv) as f:
        header = f.readline()
    seed = int(header.split("seed=")[1].split()[0])
    a = np.genfromtxt(args.csv, delimiter=",", skip_header=2)
    c = {k: i for i, k in enumerate(COLS)}
    t = a[:, c["tick"]] * PERIOD_S
    n_w = int(args.sure / PERIOD_S)
    # Kaydın sonu (çoğu zaman yere çakılma/spin) aday dışı.
    starts = np.arange(1, int(len(a) * 0.8) - n_w)
    if args.t is None:
        p_true = a[:, c["p_true"]]
        args.t = t[min(starts, key=lambda i: np.ptp(p_true[i:i + n_w]))]
    if args.t_irtifa is None:
        alt = a[:, c["alt_true"]]
        args.t_irtifa = t[max(starts, key=lambda i: abs(alt[i + n_w] - alt[i]))]
    w = (t >= args.t) & (t <= args.t + args.sure)
    wa = (t >= args.t_irtifa) & (t <= args.t_irtifa + args.sure)
    if w.sum() < 10 or wa.sum() < 10:
        sys.exit("pencere kaydin disinda")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(16, 14))
    gs = fig.add_gridspec(12, 2)
    ax = np.empty((3, 2), dtype=object)
    for r in range(3):
        ax[r, 0] = fig.add_subplot(gs[4 * r:4 * r + 4, 0])
    right = [fig.add_subplot(gs[3 * r:3 * r + 3, 1]) for r in range(4)]
    p_t = np.degrees(a[:, c["p_true"]])
    p_m = np.degrees(a[:, c["p_meas"]])

    x = ax[0, 0]
    x.plot(t, p_m, color=MEAS_C, lw=0.8, label="olculen p (jiroskop, kopru uretti)")
    x.plot(t, p_t, color=TRUE_C, lw=1.6, ls="--", label="gercek p (FlightGear)")
    x.axvspan(args.t, args.t + args.sure, color="#f6e05e", alpha=0.5, label="asagida yakinlasilan pencere (en sakin an)")
    x.set_title("1) Tam kayit: iki cizgi ust uste — fark cizgi kalinligindan kucuk")
    x.set_ylabel("p [°/s]")

    x = ax[1, 0]
    x.plot(t[w], p_m[w], "o-", color=MEAS_C, ms=3, lw=0.8, label="olculen p (her nokta bir 10 ms paketi)")
    x.plot(t[w], p_t[w], color=TRUE_C, lw=2.2, label="gercek p")
    # Ölçümün penceredeki ortalaması: gürültü ortalamada söner, kayma (bias) kalır.
    m_avg = p_m[w].mean()
    x.plot(t[w], np.full(w.sum(), m_avg), color=MEAS_C, lw=2.2, ls="--", label="olcumun ortalamasi")
    tm = t[w][len(t[w]) // 2]
    x.annotate("", xy=(tm, m_avg), xytext=(tm, p_t[w].mean()),
               arrowprops=dict(arrowstyle="<->", color="k", lw=1.4))
    x.text(tm, (m_avg + p_t[w].mean()) / 2, f"  kayma (bias) = {m_avg - p_t[w].mean():+.3f} °/s",
           va="center", fontsize=10, fontweight="bold")
    x.set_title(f"2) Sakin bir {args.sure:g} s: noktalar titriyor (gurultu), ortalamalari gercekten kaymis (bias)")
    x.set_ylabel("p [°/s]")

    x = ax[2, 0]
    e = p_m - p_t
    k = int(1 / PERIOD_S)
    x.plot(t, e, color=MEAS_C, lw=0.4, alpha=0.35, label="olcum - gercek (her paket)")
    x.plot(t[k - 1:], np.convolve(e, np.ones(k) / k, "valid"), color=MEAS_C, lw=2.4,
           label=f"1 s ortalama = bias (~{e.mean():+.3f} °/s)")
    x.axhline(0, color="k", lw=1.0, label="sifir = hatasiz sensor")
    x.axvspan(args.t, args.t + args.sure, color="#f6e05e", alpha=0.5)
    x.set_title("3) Ikisinin farki: ucagin hareketi yok olur, yalniz sensor hatasi kalir")
    x.set_ylabel("hata [°/s]")
    x.set_xlabel("kopru zamani [s]")

    x = right[0]
    x.plot(t[wa], isa_altitude(a[wa, c["baro_meas_pa"]]), "o-", color=MEAS_C, ms=3, lw=0.8,
           drawstyle="steps-post", label="barometre (20 Hz, gurultu + 30 ms gecikme)")
    x.plot(t[wa], isa_altitude(a[wa, c["baro_true_pa"]]), color="k", ls="--", lw=1.6,
           label="hatasiz barometre (gercek basinc irtifasi)")
    x.set_ylabel("basinc irtifasi [m]")
    x.set_title("Barometre: 50 ms'de bir yeni olcum (basamak), gercegi biraz geriden izler")

    x = right[1]
    x.plot(t[wa], a[wa, c["alt_gps"]], color=GPS_C, lw=1.8, drawstyle="steps-post",
           label="GPS (5 Hz, 0.2 s gecikme, birkac m kayma)")
    x.plot(t[wa], a[wa, c["alt_true"]], color=TRUE_C, lw=2.2, label="gercek irtifa (MSL)")
    x.set_ylabel("MSL irtifa [m]")
    x.set_title("GPS: 200 ms'de bir yeni olcum, 0.2 s geriden gelir")

    x = right[2]
    x.plot(t[w], a[w, c["az_meas"]] / G0, "o-", color=MEAS_C, ms=3, lw=0.8, label="ivmeolcer (gurultu + bias + olcek)")
    x.plot(t[w], a[w, c["az_true"]] / G0, color=TRUE_C, lw=2.2, label="gercek")
    x.set_ylabel("f_z [g]")
    x.set_title("Ivmeolcer yakindan: hata ~0.02 g, sinyal 1 g — tam kayitta gorunmez")

    x = right[3]
    ias = np.sqrt(np.clip(a[w, c["pitot_meas_pa"]], 0, None) * 2 / RHO0)
    x.plot(t[w], ias, "o-", color=MEAS_C, ms=3, lw=0.8, drawstyle="steps-post",
           label="pitot'tan (20 Hz, gurultu + %2'ye kadar olcek hatasi)")
    x.plot(t[w], a[w, c["airspeed"]], color=TRUE_C, lw=2.2, label="gercek")
    x.set_ylabel("hava hizi [m/s]")
    x.set_xlabel("kopru zamani [s]")
    x.set_title("Pitot yakindan")

    for x in list(ax[:, 0]) + right:
        x.grid(alpha=0.3)
        x.legend(loc="best", fontsize=8.5)
    fig.suptitle(f"Sensor hatalari yakindan — {os.path.basename(args.csv)}, seed {seed}. "
                 f"Turuncu: gercek (FlightGear), mavi/yesil: kartin gordugu (kopru uretti)", fontsize=12)
    fig.tight_layout()
    out = os.path.splitext(args.csv)[0] + "_yakin.png"
    fig.savefig(out, dpi=110)
    print(f"cizildi: {os.path.relpath(out, REPO)}")


if __name__ == "__main__":
    main()
