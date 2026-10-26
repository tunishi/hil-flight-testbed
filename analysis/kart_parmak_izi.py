"""
Kartın parmak izi: HIL uçuşunda otopilotu gerçekten kartın hesapladığının kanıtı.

Fikir: aynı C kodu iki farklı işlemcide, aynı girdiyle, float yuvarlama
düzeyinde farklı sonuç verir. Kart ARM newlib'in sinf/atan2f'ini ve FMA'yı
(a*b+c tek komut, tek yuvarlama) kullanır; PC x86 libm'ini. IEEE 754 toplama,
çarpma, bölme ve karekökün her işlemcide aynı sonucu vermesini zorunlu kılar,
sin/atan2 gibi kütüphane fonksiyonlarında böyle bir zorunluluk yoktur.

Test: kaydın ham sensör akışı ve hedefleri PC'deki otopilot DLL'inden offline
geçirilir, DLL'in kestirimi kayıttaki kestirimle float32 düzeyinde karşılaştırılır.
  - SIL kaydı (kestirimi DLL yaptı)  -> her tikte fark tam 0 beklenir (bit bit aynı)
  - HIL kaydı (kestirimi kart yaptı) -> fark ilk tiklerden itibaren sıfırdan farklı
    ama çok küçük beklenir (tutumda ~1e-7 rad)
Kontrol: hava hızı yolu yalnız temel işlemlerden oluşur (karekök, toplama,
çarpma); HIL kaydında da bit bit aynı çıkması, iki tarafa aynı girdinin aynı
tikte verildiğini gösterir. Yani fark girdiden değil, hesabı yapan işlemciden.

Kayıt, alındığı andaki otopilot koduyla karşılaştırılmalı. --rev verilirse o
git sürümündeki autopilot/ kaynağı çıkarılıp ayrı bir DLL olarak derlenir.
Kart ve FlightGear gerekmez.

Kullanım:
  python analysis/kart_parmak_izi.py
      varsayılan kontrollü çift: aynı kodla (83758aa) uçulmuş SIL ve HIL kaydı
  python analysis/kart_parmak_izi.py data/hil/hil_seed42_20261023_203751.csv
      şu anki kodla
  python analysis/kart_parmak_izi.py --rev 83758aa kayit1.csv kayit2.csv
Çıktı: özet tablo + data/hil/parmak_izi.png
"""
import argparse
import io
import os
import subprocess
import sys
import tarfile

import numpy as np
import pandas as pd

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, REPO)

import icd  # noqa: E402

DT = 0.01
EST = ["roll", "pitch", "yaw", "alt", "vz", "airspeed"]
LABEL = {"roll": "roll", "pitch": "pitch", "yaw": "heading", "alt": "irtifa",
         "vz": "dikey hız", "airspeed": "hava hızı"}
LABEL_ASCII = {**LABEL, "vz": "dikey hiz", "airspeed": "hava hizi"}  # konsol cp1254 olabilir
DEFAULT_REV = "83758aa"
DEFAULT_PAIR = ["data/sil/sil_seed42_20261023_162134.csv", "data/hil/hil_seed42_20261023_164313.csv"]

SIL_C, HIL_C, INK, INK2, GRID = "#2a78d6", "#eb6834", "#0b0b0b", "#52514e", "#e4e3df"


def load_autopilot(rev):
    """Otopilot sarmalayıcısını (autopilot/sil.py) yükler; rev verilirse o
    sürümün kaynağından. sil.py DLL'i kendi dizinine derler."""
    if rev:
        root = os.path.join(REPO, "autopilot", "build", f"rev_{rev}")
        if not os.path.exists(os.path.join(root, "autopilot", "sil.py")):
            tar = subprocess.check_output(["git", "-C", REPO, "archive", rev, "autopilot"])
            with tarfile.open(fileobj=io.BytesIO(tar)) as t:
                t.extractall(root, filter="data")
        sys.path.insert(0, root)
    from autopilot import sil
    return sil


def sensor_from_row(r, seq):
    return icd.Sensor(
        seq=seq, t_us=int(r.imu_t_us),
        imu_t_us=int(r.imu_t_us), mag_t_us=int(r.mag_t_us), baro_t_us=int(r.baro_t_us),
        pitot_t_us=int(r.pitot_t_us), gps_t_us=int(r.gps_t_us),
        gyro=(r.p_meas, r.q_meas, r.r_meas), accel=(r.ax_meas, r.ay_meas, r.az_meas),
        mag=(r.mx_meas, r.my_meas, r.mz_meas), baro_pa=r.baro_meas_pa, pitot_pa=r.pitot_meas_pa,
        gps_lat_e7=0, gps_lon_e7=0, gps_alt_m=0.0, gps_vel_ned=(0.0, 0.0, 0.0),
        valid=int(r.valid), gps_fix=3)


def replay(sil, path):
    """(kayit DataFrame, DLL kestirimi [n x 6], kayıttaki kestirim [n x 6])"""
    # round_trip: pandas'ın varsayılan ayrıştırıcısı son basamağı yuvarlayabiliyor.
    d = pd.read_csv(path, comment="#", float_precision="round_trip")
    ap = sil.Autopilot()
    prev = (0.0, 0.0, 0.0, 0)
    out = np.empty((len(d), len(EST)))
    for k, r in enumerate(d.itertuples(index=False)):
        # Uçuş koşucusu hedefleri adımdan SONRA ayarlar: k. satırın hedefi k+1. adımda
        # geçerli (HIL'de command çerçevesi bir sonraki sensör çerçevesinin önünde gider).
        ap.set_targets(prev[0], prev[1], prev[2], engaged=bool(prev[3]))
        e = ap.step(sil.sensors_from_icd(sensor_from_row(r, k)), DT).est
        out[k] = (e.roll, e.pitch, e.yaw, e.alt, e.vz, e.airspeed)
        prev = (float(r.tgt_alt), float(r.tgt_hdg), float(r.tgt_spd), int(r.engaged))
    rec = d[["est_" + n for n in EST]].to_numpy()
    return d, out, rec


def compare(out, rec):
    """float32 düzeyinde |fark|; kestirimi olmayan (telemetri kayıp) tikler NaN."""
    a = out.astype(np.float32).astype(float)
    b = rec.astype(np.float32).astype(float)
    diff = np.abs(a - b)
    j = EST.index("yaw")
    diff[:, j] = np.minimum(diff[:, j], 2 * np.pi - diff[:, j])
    return diff


def main():
    ap_ = argparse.ArgumentParser()
    ap_.add_argument("kayitlar", nargs="*", help="SIL/HIL kayıtları (CSV)")
    ap_.add_argument("--rev", help="kayıtların alındığı otopilot kodunun git sürümü (varsayılan: şu anki kod)")
    ap_.add_argument("--png", default=os.path.join(REPO, "data", "hil", "parmak_izi.png"))
    args = ap_.parse_args()
    paths, rev = args.kayitlar, args.rev
    if not paths:
        paths, rev = [os.path.join(REPO, p) for p in DEFAULT_PAIR], rev or DEFAULT_REV

    sil = load_autopilot(rev)
    print(f"otopilot kodu: {rev or 'su anki calisma kopyasi'}")
    results = []
    for p in paths:
        d, out, rec = replay(sil, p)
        diff = compare(out, rec)
        ok = ~np.isnan(diff).any(axis=1)
        mode = "HIL" if "hil" in os.path.basename(p).lower() else "SIL"
        print(f"\n{os.path.relpath(p, REPO)}  [{mode}]  {len(d)} tik, karsilastirilan {ok.sum()}")
        print(f"  {'buyukluk':10s} {'bit bit ayni':>13s} {'max |fark|':>12s} {'ilk fark (tik)':>15s}")
        same = []
        for j, n in enumerate(EST):
            col = diff[ok, j]
            nz = np.flatnonzero(col > 0)
            pct = 100 * np.mean(col == 0)
            same.append(pct)
            unit = " rad" if n in ("roll", "pitch", "yaw") else (" m" if n == "alt" else " m/s")
            first = str(nz[0]) if len(nz) else "-"
            print(f"  {LABEL_ASCII[n]:10s} {pct:12.2f}% {col.max():11.3g}{unit:4s} {first:>11s}")
        results.append((mode, os.path.basename(p), np.array(same), diff, ok))

    plot(results, rev, args.png)


def plot(results, rev, png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.size": 10, "axes.edgecolor": INK2, "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2, "text.color": INK})
    hil = [r for r in results if r[0] == "HIL"]
    fig, ax = plt.subplots(2 if hil else 1, 1, figsize=(10, 8.5 if hil else 4.5), squeeze=False)
    ax = ax[:, 0]

    # 1) Bit bit aynı tik oranı, kayıt başına
    x = ax[0]
    y = np.arange(len(EST))
    h = 0.8 / len(results)
    for i, (mode, name, same, _, _) in enumerate(results):
        color = SIL_C if mode == "SIL" else HIL_C
        yy = y - 0.4 + h * (i + 0.5)
        x.barh(yy, same, height=h * 0.85, color=color, label=f"{mode}: {name}", zorder=2)
        for yi, v in zip(yy, same):
            x.text(min(v, 100) + 1, yi, f"%{v:.1f}", va="center", fontsize=8.5, color=INK2)
    x.set_yticks(y, [LABEL[n] for n in EST])
    x.invert_yaxis()
    x.set_xlim(0, 112)
    x.set_xlabel("kayıttaki kestirimle bit bit aynı çıkan tik oranı [%]")
    x.set_title("Aynı sensör akışı, aynı C kodu, PC'de yeniden hesaplandı", loc="left", fontsize=11, pad=24)
    x.grid(axis="x", color=GRID, zorder=0)
    x.legend(loc="lower left", bbox_to_anchor=(0, 1.0), ncol=2, fontsize=8.5, frameon=False)

    # 2) HIL: kartın tutum kestirimi ile PC'nin farkı, zaman içinde
    if hil:
        x = ax[1]
        mode, name, _, diff, ok = hil[-1]
        t = np.arange(len(diff)) * DT
        x.semilogy(t[ok], np.degrees(diff[ok, EST.index("roll")]) + 1e-12, ".", ms=1.5, color=INK2)
        x.set_ylim(1e-8, 1e-4)
        x.set_xlabel("zaman [s]")
        x.set_ylabel("|kart − PC|, roll [°]")
        x.set_title(f"HIL kaydında roll kestirimi farkı ({name})\n"
                    "SIL kaydında aynı fark her tikte tam 0; log eksende 0 çizilemez, "
                    "bu kayıtta da bit bit aynı çıkan tikler grafikte görünmez",
                    loc="left", fontsize=10)
        x.grid(color=GRID, which="major")

    fig.suptitle("Kartın parmak izi: HIL'de otopilotu başka bir işlemci hesapladı"
                 + (f"  (otopilot kodu {rev})" if rev else ""), x=0.01, ha="left", fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    os.makedirs(os.path.dirname(png), exist_ok=True)
    fig.savefig(png, dpi=110, facecolor="#fcfcfb")
    print(f"\ngrafik: {os.path.relpath(png, REPO)}")


if __name__ == "__main__":
    main()
