"""
Kestirim replay'i: kaydedilmiş canlı zincir akışını (data/chain/*.csv) otopilot
C çekirdeğinden offline geçirir ve kestirimi FlightGear'ın gerçeğiyle
karşılaştırır (Karar 11: kayıt + replay).

Aynı C kodu iki kez koşar:
  filtre         : varsayılan kazançlar (ivmeölçer + manyetometre düzeltmesi açık)
  yalnız jiroskop: bütün düzeltme kazançları 0 — filtre ivmeölçeri dinlemeseydi
                   ne olurdu? Bias'ın açıya nasıl biriktiğini gösterir.

Tutum hatası tek bir sayı olarak da verilir: gerçek ve kestirilen yönelim
arasındaki toplam dönüş açısı. Euler açıları pitch ±90°'de (spin) anlamını
yitirir, bu ölçü yitirmez.

Eski kayıtlarda sensör zaman damgaları yoksa sensör oranlarından (params.yaml)
yeniden kurulur; köprü ile aynı kural (tik // bölen değişince yeni örnek).

Kullanım: python analysis/estimator_replay.py data/chain/<kayit>.csv [--son 80]
Çıktı: kaydın yanına <kayit>_kestirim.png
"""
import argparse
import math
import os
import sys

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, REPO)

from autopilot.sil import F3, Autopilot, Sensors, default_config  # noqa: E402
from bridge.sensors import TICK_HZ, TICK_US, load_params  # noqa: E402
from bridge.transform import dcm_body_from_ned  # noqa: E402
from bridge.transform.kinematics import isa_altitude  # noqa: E402

DT = 1.0 / TICK_HZ
TRUE_C, EST_C, GYRO_C = "#c05621", "#2b6cb0", "#718096"


def load(path):
    with open(path) as f:
        header = f.readline()
        cols = f.readline().strip().split(",")
    a = np.genfromtxt(path, delimiter=",", skip_header=2)
    return header, {k: i for i, k in enumerate(cols)}, a


def sensor_rows(a, c):
    """Her tik için çekirdek girdisi (Sensors) üretir."""
    p = load_params()
    decim = {k: TICK_HZ // p[k]["rate_hz"] for k in ("gyro", "mag", "baro", "pitot", "gps")}
    has_ts = "imu_t_us" in c
    last = {}
    stamp = {}
    for row in a:
        tick = int(row[c["tick"]])
        if has_ts:
            ts = {k: int(row[c[f"{k}_t_us"]]) for k in ("imu", "mag", "baro", "pitot", "gps")}
            valid = int(row[c["valid"]])
        else:
            for k in decim:
                if k not in last or tick // decim[k] != last[k] // decim[k]:
                    last[k] = tick
                    stamp[k] = tick * TICK_US
            ts = {"imu": stamp["gyro"], "mag": stamp["mag"], "baro": stamp["baro"],
                  "pitot": stamp["pitot"], "gps": stamp["gps"]}
            valid = 0x3F
        yield Sensors(imu_t_us=ts["imu"], mag_t_us=ts["mag"], baro_t_us=ts["baro"],
                      pitot_t_us=ts["pitot"], gps_t_us=ts["gps"],
                      gyro=F3(*(row[c[k]] for k in ("p_meas", "q_meas", "r_meas"))),
                      accel=F3(*(row[c[k]] for k in ("ax_meas", "ay_meas", "az_meas"))),
                      mag=F3(*(row[c[k]] for k in ("mx_meas", "my_meas", "mz_meas"))),
                      baro_pa=row[c["baro_meas_pa"]], pitot_pa=row[c["pitot_meas_pa"]], valid=valid)


def run(a, c, cfg):
    ap = Autopilot(cfg)
    out = []
    for s in sensor_rows(a, c):
        e = ap.step(s, DT).est
        out.append((e.roll, e.pitch, e.yaw, *e.gyro_bias, e.alt, e.airspeed))
    return np.array(out)


def attitude_error_deg(true_eul, est_eul):
    """Gerçek ve kestirilen yönelim arasındaki toplam açı [°] (Euler tekilliğinden bağımsız)."""
    err = np.empty(len(true_eul))
    for i, (t, e) in enumerate(zip(true_eul, est_eul)):
        R = dcm_body_from_ned(*t) @ dcm_body_from_ned(*e).T
        err[i] = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))
    return err


def wrap_deg(x):
    return (x + 180.0) % 360.0 - 180.0


def main():
    ap_ = argparse.ArgumentParser()
    ap_.add_argument("csv")
    ap_.add_argument("--son", type=float, help="bu saniyeden sonrasini kullanma (ornegin yere carpma)")
    args = ap_.parse_args()

    header, c, a = load(args.csv)
    if args.son is not None:
        a = a[a[:, c["tick"]] * DT <= args.son]
    t = a[:, c["tick"]] * DT
    true_eul = np.radians(a[:, [c["roll"], c["pitch"], c["heading"]]])

    f = run(a, c, default_config())
    cfg0 = default_config()
    cfg0.kp_acc = cfg0.ki_acc = cfg0.kp_mag = cfg0.ki_mag = 0.0
    g = run(a, c, cfg0)

    err_f = attitude_error_deg(true_eul, f[:, :3])
    err_g = attitude_error_deg(true_eul, g[:, :3])
    true_palt = isa_altitude(a[:, c["baro_true_pa"]])
    alt_err = f[:, 6] - true_palt

    print(f"{os.path.basename(args.csv)}: {t[-1]:.1f} s")
    print(f"  toplam tutum hatasi  filtre: RMS {np.sqrt(np.mean(err_f ** 2)):.2f}°  max {err_f.max():.2f}°"
          f"   |   yalniz jiroskop: RMS {np.sqrt(np.mean(err_g ** 2)):.2f}°  max {err_g.max():.2f}°")
    for i, name in enumerate(("roll", "pitch", "heading")):
        e = wrap_deg(np.degrees(f[:, i] - true_eul[:, i]))
        print(f"  {name:<8} hatasi  RMS {np.sqrt(np.mean(e ** 2)):.2f}°")
    print(f"  irtifa hatasi (basinc irtifasina gore)  RMS {np.sqrt(np.mean(alt_err ** 2)):.2f} m")
    gerr = np.degrees(a[:, [c["p_meas"], c["q_meas"], c["r_meas"]]] - a[:, [c["p_true"], c["q_true"], c["r_true"]]])
    print("  jiroskop bias'i  gercek (kayit ortalamasi) / filtrenin son tahmini [°/s]:")
    for i, ax in enumerate("pqr"):
        print(f"    {ax}: {gerr[:, i].mean():+.4f} / {math.degrees(f[-1, 3 + i]):+.4f}")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(5, 1, figsize=(13, 17), sharex=True)
    for i, (name, row) in enumerate((("roll", 0), ("pitch", 1))):
        x = ax[i]
        x.plot(t, np.degrees(true_eul[:, row]), color=TRUE_C, lw=2.4, label="gercek (FlightGear)")
        x.plot(t, np.degrees(g[:, row]), color=GYRO_C, lw=1.2, ls="--", label="yalniz jiroskop toplansaydi")
        x.plot(t, np.degrees(f[:, row]), color=EST_C, lw=1.2, label="kartin filtresi (kestirim)")
        x.set_ylabel(f"{name} [°]")
        x.set_title(f"{name}: kestirim gercegi izliyor")

    x = ax[2]
    x.plot(t, err_g, color=GYRO_C, lw=1.2, label="yalniz jiroskop: hata zamanla buyur (bias birikir)")
    x.plot(t, err_f, color=EST_C, lw=1.2, label="filtre: hata sinirli kalir")
    x.set_ylabel("toplam tutum hatasi [°]")
    x.set_title("Kestirim hatasi = kestirilen yonelim ile gercek arasindaki aci")

    x = ax[3]
    k = 10 * TICK_HZ
    for i, (axn, col) in enumerate((("p", "#2b6cb0"), ("q", "#805ad5"), ("r", "#319795"))):
        if len(gerr) > k:
            x.plot(t[k - 1:], np.convolve(gerr[:, i], np.ones(k) / k, "valid"), color=col, lw=3.0, alpha=0.35,
                   label=f"{axn}: gercek bias (olcum - gercek, 10 s ortalama)")
        x.plot(t, np.degrees(f[:, 3 + i]), color=col, lw=1.4, label=f"{axn}: filtrenin tahmini")
    x.axhline(0, color="k", lw=0.8)
    x.set_ylabel("[°/s]")
    x.set_title("Jiroskop bias'i: filtre sensorun sabit kaymasini kendisi buluyor (gercegi hic gormeden)")

    x = ax[4]
    x.plot(t, isa_altitude(a[:, c["baro_meas_pa"]]), color="#a0aec0", lw=0.8, label="ham barometre")
    x.plot(t, true_palt, color=TRUE_C, lw=2.4, label="gercek basinc irtifasi")
    x.plot(t, f[:, 6], color=EST_C, lw=1.2, label="kestirim (baro + ivme)")
    x.set_ylabel("irtifa [m]")
    x.set_xlabel("zaman [s]")
    x.set_title("Irtifa kestirimi")

    for x in ax:
        x.grid(alpha=0.3)
        x.legend(loc="best", fontsize=9)
    fig.suptitle(f"Tamamlayici filtre — otopilot C kodu, kayitli gercek ucus uzerinde replay\n"
                 f"{os.path.basename(args.csv)} | toplam tutum hatasi RMS: filtre {np.sqrt(np.mean(err_f ** 2)):.1f}°, "
                 f"yalniz jiroskop {np.sqrt(np.mean(err_g ** 2)):.1f}°", fontsize=12)
    fig.tight_layout()
    out = os.path.splitext(args.csv)[0] + "_kestirim.png"
    fig.savefig(out, dpi=110)
    print(f"  cizildi: {os.path.relpath(out, REPO)}")


if __name__ == "__main__":
    main()
