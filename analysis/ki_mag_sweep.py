"""
ki_mag taraması: manyetometreden bias öğrenme kazancı yaw bias'ını ve heading
kestirimini nasıl etkiliyor?

Arka plan (2026-10-23): SIL ve HIL uçuşlarında 30° dönüşten sonra heading
kestirimi gerçekten yavaşça ayrıldı. Sebep: manyetometre modelindeki hard/soft
iron kalibrasyon artığı heading'e bağlı bir hata verir (~73°'de ~−1°, ~100°'de
~+4,5°); dönüş boyunca değişen bu hatayı filtre jiroskop bias'ı diye öğreniyor
(yaw bias tahmini 0,040 °/s'lik gerçekten −0,024'e indi). ki_mag ayrı ve küçük
olursa mag hatası bias'a yazılmaz; yaw bias yalnız ivmeölçerden (yatışlı
anlarda) ve çok yavaş mag'den öğrenilir.

Kestirim açık döngüdür (sensör akışını etkilemez), bu yüzden kayıt üzerinde
farklı kazançlarla yeniden koşturmak geçerli bir karşılaştırmadır (Karar 11).

Kullanım: python analysis/ki_mag_sweep.py
Çıktı: tablo + data/sil/ki_mag_sweep.png
"""
import math
import os
import sys

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, REPO)

from analysis.estimator_replay import DT, attitude_error_deg, load, run, wrap_deg  # noqa: E402
from autopilot.sil import default_config  # noqa: E402

LOGS = [
    # (yol, kullanılacak son saniye, etiket)
    ("data/sil/sil_seed42_20261023_015244.csv", None, "SIL-1 (otopilot)"),
    ("data/sil/sil_seed42_20261023_162134.csv", None, "SIL-2 (otopilot)"),
    ("data/hil/hil_seed42_20261023_164313.csv", None, "HIL-1 (otopilot)"),
    ("data/chain/chain_seed42_20261019_202036.csv", 80.0, "elle-1"),
    ("data/chain/chain_seed42_20261019_212437.csv", 80.0, "elle-2"),
    ("data/chain/chain_seed42_20261019_224102.csv", 80.0, "elle-3"),
    ("data/chain/chain_seed42_20261020_114700.csv", 80.0, "elle-4"),
]
# (kp_mag, ki_mag). cf.c'deki ölçek düzeltmesinden (bh²) sonra kp_mag gerçekten
# [1/s]; düzeltmeden önceki etkin değer 0,1 * 0,28 ≈ 0,028 idi.
CONFIGS = [(kp, ki) for kp in (0.03, 0.1, 0.2) for ki in (0.005, 0.002, 0.001, 0.0)]
SKIP_S = 10.0  # hizalama + ilk oturma metriğe girmesin


def evaluate(a, c, kp_mag, ki_mag):
    cfg = default_config()
    cfg.kp_mag = kp_mag
    cfg.ki_mag = ki_mag
    f = run(a, c, cfg)  # roll, pitch, yaw, bias p q r, alt, airspeed
    t = a[:, c["tick"]] * DT
    m = t >= SKIP_S
    true_eul = np.radians(a[:, [c["roll"], c["pitch"], c["heading"]]])
    hdg_err = wrap_deg(np.degrees(f[:, 2]) - a[:, c["heading"]])
    r_bias_true = np.degrees(a[:, c["r_meas"]] - a[:, c["r_true"]])
    # gerçek bias gürültülü ölçüm farkından: 10 s'lik kayan ortalama
    k = int(10 / DT)
    r_bias_true = np.convolve(r_bias_true, np.ones(k) / k, mode="same")
    bias_err = np.degrees(f[:, 5]) - r_bias_true
    att = attitude_error_deg(true_eul[m][::10], f[m][::10, :3])
    return {
        "hdg_rms": math.sqrt(np.mean(hdg_err[m] ** 2)),
        "hdg_max": np.max(np.abs(hdg_err[m])),
        "hdg_end": np.mean(hdg_err[t >= t[-1] - 10]),
        "bias_rms": math.sqrt(np.mean(bias_err[m] ** 2)),
        "bias_end": np.mean(bias_err[t >= t[-1] - 10]),
        "att_rms": math.sqrt(np.mean(att ** 2)),
        "t": t, "hdg_err": hdg_err, "bias_est": np.degrees(f[:, 5]), "bias_true": r_bias_true,
    }


def main():
    results = {}
    for path, son, label in LOGS:
        _, c, a = load(os.path.join(REPO, path))
        if son is not None:
            a = a[a[:, c["tick"]] * DT <= son]
        results[label] = {cf: evaluate(a, c, *cf) for cf in CONFIGS}

    print("her hucre: heading RMS [°] / son 10 s heading hatasi [°] / yaw bias hatasi RMS [°/s]")
    print(f"{'(kp_mag, ki_mag)':18s}" + "".join(f"{l:>20s}" for l in results))
    for cf in CONFIGS:
        print(f"{str(cf):18s}" + "".join(
            f"{results[l][cf]['hdg_rms']:5.2f}/{results[l][cf]['hdg_end']:+5.2f}/{results[l][cf]['bias_rms']:.3f}".rjust(20)
            for l in results))
    print("\nortalama (tum kayitlar) / yalniz otopilot ucuslari:")
    auto = [l for l in results if "otopilot" in l]
    for cf in CONFIGS:
        rs = [results[l][cf] for l in results]
        ra = [results[l][cf] for l in auto]
        print(f"  {str(cf):16s} heading RMS {np.mean([r['hdg_rms'] for r in rs]):.2f}° / {np.mean([r['hdg_rms'] for r in ra]):.2f}°  "
              f"bias RMS {np.mean([r['bias_rms'] for r in rs]):.4f} / {np.mean([r['bias_rms'] for r in ra]):.4f} °/s  "
              f"tutum RMS {np.mean([r['att_rms'] for r in rs]):.2f}° / {np.mean([r['att_rms'] for r in ra]):.2f}°")
    plot(results)


def plot(results):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    show = ["SIL-2 (otopilot)", "HIL-1 (otopilot)"]
    fig, ax = plt.subplots(2, 2, figsize=(14, 8), sharex="col")
    cmap = plt.get_cmap("viridis")
    for j, label in enumerate(show):
        res = results[label]
        for i, (cf, r) in enumerate(res.items()):
            if cf[1] not in (0.005, 0.002):
                continue
            col = cmap(i / max(1, len(res) - 1))
            ax[0, j].plot(r["t"], r["hdg_err"], color=col, lw=1.0, label=f"kp_mag={cf[0]}, ki_mag={cf[1]}")
            ax[1, j].plot(r["t"], r["bias_est"], color=col, lw=1.0)
        r = next(iter(res.values()))
        ax[1, j].plot(r["t"], r["bias_true"], color="#c05621", lw=2.2, label="gercek (10 s ort.)")
        ax[0, j].set_title(label)
        ax[0, j].set_ylabel("heading hatasi [°]")
        ax[1, j].set_ylabel("yaw jiroskop bias'i [°/s]")
        ax[1, j].set_xlabel("zaman [s]")
        ax[1, j].set_ylim(-0.1, 0.15)
        ax[0, j].axvline(100, color="k", lw=0.8, ls=":")
        ax[1, j].axvline(100, color="k", lw=0.8, ls=":")
        for x in ax[:, j]:
            x.grid(alpha=0.3)
    ax[0, 0].legend(fontsize=8)
    ax[1, 0].legend(fontsize=8)
    fig.suptitle("kp_mag / ki_mag taramasi — kayittan offline (100. s: 30° donus)")
    fig.tight_layout()
    out = os.path.join(REPO, "data", "sil", "ki_mag_sweep.png")
    fig.savefig(out, dpi=100)
    print(f"grafik: {os.path.relpath(out, REPO)}")


if __name__ == "__main__":
    main()
