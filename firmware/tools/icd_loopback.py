"""
ICD loopback testi — köprü ile kart arasında gerçek paketlerle uçtan uca doğrulama.

Karttaki firmware (loopback modu) her sensör paketine, alanların basit
toplamlarından oluşan bir aktüatör paketiyle cevap verir (firmware/src/main.c,
loopback_fill). Bu betik:
  - seed'li rastgele sensör paketleri üretir, 100 Hz tempoda yollar
  - her cevabı aynı toplamları float32'de kendisi hesaplayarak doğrular
  - belirli oranda kasıtlı bozuk CRC'li çerçeve yollar; kartın bunlara cevap
    vermemesini ve hata sayacını tam o kadar artırmasını bekler
  - gidiş-dönüş süresini (PC) ve periyot/hesap süresini (kart DWT) kaydeder

Tempo kuralı: bir tik geç kalırsa kaçırılan tikler ATLANIR, art arda
yollanmaz (DESIGN.md Karar 7 notu). Cevap bir tik süresi (10 ms) içinde
gelmezse kayıp sayılır (Karar 6).

Kullanım:
  python icd_loopback.py                  # 2000 paket (20 s), %1 bozuk çerçeve
  python icd_loopback.py -n 60000         # 10 dakika
  python icd_loopback.py --corrupt 0 --seed 7

Çıktı: data/spike/ altına CSV (ham, seed başlıkta) + PNG.
"""
import argparse
import csv
import gc
import math
import os
import sys
import time
from datetime import datetime

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)

import icd  # noqa: E402
from bridge.mcu_link import McuLink  # noqa: E402

MCU_HZ = 96_000_000
PERIOD_S = 0.010
DATA_DIR = os.path.join(REPO, "data", "spike")
f32 = np.float32


def random_sensor(rng, seq, t_us):
    v3 = lambda scale: tuple(float(x) for x in rng.normal(0, scale, 3).astype(f32))  # noqa: E731
    return icd.Sensor(
        seq=seq, t_us=t_us, imu_t_us=t_us, mag_t_us=t_us - t_us % 20000,
        baro_t_us=t_us - t_us % 50000, pitot_t_us=t_us - t_us % 50000,
        gps_t_us=t_us - t_us % 200000,
        gyro=v3(0.5), accel=v3(10.0), mag=v3(40.0),
        baro_pa=float(f32(rng.uniform(80000, 101325))), pitot_pa=float(f32(rng.uniform(0, 800))),
        gps_lat_e7=int(rng.integers(-900000000, 900000000)),
        gps_lon_e7=int(rng.integers(-1800000000, 1800000000)),
        gps_alt_m=float(f32(rng.uniform(0, 3000))), gps_vel_ned=v3(20.0),
        valid=int(rng.integers(0, 64)), gps_fix=int(rng.choice([0, 3])),
    )


def expected(s):
    """firmware/src/main.c loopback_fill ile aynı sırada, float32'de."""
    def fsum(*xs):
        acc = f32(xs[0])
        for x in xs[1:]:
            acc = f32(acc + f32(x))
        return acc
    return (fsum(*s.gyro), fsum(*s.accel), fsum(*s.mag),
            fsum(s.baro_pa, s.pitot_pa, s.gps_alt_m, *s.gps_vel_ned), s.valid)


def check(s, a):
    ail, ele, rud, thr, status = expected(s)
    return (f32(a.aileron) == ail and f32(a.elevator) == ele and f32(a.rudder) == rud
            and f32(a.throttle) == thr and a.status == status)


def corrupt(frame, rng):
    b = bytearray(frame)
    i = int(rng.integers(4, len(b)))   # sync/id/len dışında bir bayt
    b[i] ^= 1 << int(rng.integers(0, 8))
    return bytes(b)


def run(link, n, seed, corrupt_rate):
    rng = np.random.default_rng(seed)
    rows = []
    sent_corrupt = 0
    skipped = 0
    rx_err0 = None
    corrupt_seen_by_last_reply = 0

    next_t = time.perf_counter() + PERIOD_S
    for seq in range(n):
        # Paket tikten ÖNCE hazırlanır; tik anında yalnız yazma yapılır.
        s = random_sensor(rng, seq, seq * 10000)
        frame = icd.encode(s)
        bad = corrupt(frame, rng) if corrupt_rate > 0 and rng.random() < corrupt_rate else None

        now = time.perf_counter()
        if now > next_t + PERIOD_S:
            # Geç kaldık: kaçırılan tikleri atla, ızgaraya yeniden otur.
            miss = math.floor((now - next_t) / PERIOD_S)
            skipped += miss
            next_t += miss * PERIOD_S
        while time.perf_counter() < next_t:
            pass
        next_t += PERIOD_S

        t_send = time.perf_counter()
        act, rtt = link.exchange_frame(frame, seq, PERIOD_S)

        if act is None:
            rows.append((seq, t_send, rtt, -1, -1, 0, -1))
        else:
            if rx_err0 is None:
                rx_err0 = act.rx_errors - sent_corrupt  # kart açılışından kalan sayaç
            corrupt_seen_by_last_reply = sent_corrupt
            rows.append((seq, t_send, rtt, act.period_cyc, act.compute_cyc,
                         1 if check(s, act) else 0, act.rx_errors))

        if bad is not None:
            # Bozuk kopya cevaptan SONRA, iki tik arasında yollanır; böylece
            # sağlam paketlerin zamanlamasını kirletmez. Kart cevap vermemeli,
            # yalnız hata sayacını artırmalı (bir sonraki cevapta görünür).
            link.send_raw(bad)
            sent_corrupt += 1
    return rows, corrupt_seen_by_last_reply, skipped, rx_err0 or 0


def report(rows, seed, corrupt_rate, sent_corrupt, skipped, rx_err0, link):
    a = np.array(rows, dtype=float)
    t = a[:, 1] - a[:, 1][0]
    rtt_ms = a[:, 2] * 1e3
    got = a[:, 3] >= 0
    ok = a[:, 5] == 1
    period_ms = a[got, 3][1:] / MCU_HZ * 1e3
    compute_us = a[got, 4] / MCU_HZ * 1e6
    last_rx_err = int(a[got, 6][-1]) - rx_err0 if got.any() else 0
    n = len(rows)

    over = got & (rtt_ms > PERIOD_S * 1e3)
    print(f"\nseed={seed}  paket={n}  bozuk cerceve orani={corrupt_rate}")
    print(f"  cevap gelen          {int(got.sum())}/{n}   hic gelmeyen {n - int(got.sum())}"
          f"   10 ms'den gec gelen {int(over.sum())}   eski tikten gelip atilan {link.late}")
    print(f"  icerigi dogru        {int(ok.sum())}/{int(got.sum())}")
    print(f"  bozuk cerceve        yollanan {sent_corrupt}, kartin saydigi {last_rx_err}"
          f"   {'OK' if last_rx_err == sent_corrupt else 'UYUSMUYOR'}")
    print(f"  atlanan tik          {skipped}")
    g = rtt_ms[got]
    print(f"  PC gidis-donus       medyan {np.median(g):.3f}  p99 {np.percentile(g, 99):.3f}"
          f"  max {g.max():.3f} ms")
    dev_us = (period_ms - PERIOD_S * 1e3) * 1e3
    print(f"  kart periyot jitter  std {dev_us.std():.1f} us  medyan |sapma| {np.median(np.abs(dev_us)):.1f} us")
    print(f"  kart hesap suresi    medyan {np.median(compute_us):.2f}  max {compute_us.max():.2f} us")

    os.makedirs(DATA_DIR, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    base = os.path.join(DATA_DIR, f"icd_loopback_seed{seed}_{stamp}")
    with open(base + ".csv", "w", newline="") as f:
        f.write(f"# seed={seed} corrupt_rate={corrupt_rate} mcu_hz={MCU_HZ} period_s={PERIOD_S}\n")
        w = csv.writer(f)
        w.writerow(["seq", "t_send_s", "rtt_ms", "mcu_period_cyc", "mcu_compute_cyc", "content_ok", "mcu_rx_errors"])
        for r, tt, rt in zip(rows, t, rtt_ms):
            w.writerow([r[0], f"{tt:.6f}", f"{rt:.4f}", int(r[3]), int(r[4]), r[5], int(r[6])])

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(2, 2, figsize=(13, 8))
    blue, red, orange = "#2b6cb0", "#c53030", "#c05621"

    x = ax[0, 0]
    x.hist(g, bins=100, color=blue)
    x.axvline(np.median(g), color="k", ls="--", lw=1, label=f"medyan {np.median(g):.3f} ms")
    x.axvline(np.percentile(g, 99), color=orange, ls="--", lw=1, label=f"p99 {np.percentile(g, 99):.3f} ms")
    x.set_yscale("log")
    x.set_xlabel("gidis-donus [ms]")
    x.set_ylabel("paket")
    x.set_title(f"PC: sensor -> aktuator gidis-donus (n={int(got.sum())})")
    x.legend()

    x = ax[0, 1]
    x.plot(t[got], rtt_ms[got], ".", ms=2, color=blue, label="cevap geldi")
    if (~got).any():
        x.plot(t[~got], np.full((~got).sum(), PERIOD_S * 1e3), "x", color=red, label="kayip")
    x.axhline(PERIOD_S * 1e3, color=red, lw=1)
    x.set_xlabel("zaman [s]")
    x.set_ylabel("gidis-donus [ms]")
    x.set_title("PC: zamana gore (kirmizi cizgi = 10 ms tik)")
    x.legend()

    x = ax[1, 0]
    lim = 500.0
    inside = np.abs(dev_us) <= lim
    x.hist(dev_us[inside], bins=120, color=blue)
    x.set_yscale("log")
    x.set_xlabel("periyot sapmasi [us]  (0 = tam 10 ms)")
    x.set_ylabel("paket")
    x.set_title(f"Kart: periyot jitter'i (std {dev_us[inside].std():.1f} us; "
                f"|sapma|>{lim:.0f} us: {int((~inside).sum())} paket)")

    x = ax[1, 1]
    x.hist(compute_us, bins=100, color=blue)
    x.set_yscale("log")
    x.set_xlabel("cerceve tamam -> cevap hazir [us]")
    x.set_ylabel("paket")
    x.set_title(f"Kart: cozme + loopback + kodlama (medyan {np.median(compute_us):.2f} us)")

    fig.suptitle(f"ICD loopback — seed {seed}, {n} paket, bozuk cerceve %{corrupt_rate * 100:.1f}, "
                 f"{datetime.now().strftime('%Y-%m-%d %H:%M')}")
    fig.tight_layout()
    fig.savefig(base + ".png", dpi=130)
    print(f"  kayit: {os.path.relpath(base, REPO)}.csv / .png")

    return ok.sum() == got.sum() and last_rx_err == sent_corrupt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-n", type=int, default=2000)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--corrupt", type=float, default=0.01, help="bozuk cerceve orani (0..1)")
    ap.add_argument("--port", default=None)
    args = ap.parse_args()

    with McuLink(args.port) as link:
        print(f"port: {link.port}")
        gc.disable()
        try:
            res = run(link, args.n, args.seed, args.corrupt)
        finally:
            gc.enable()
        passed = report(*res[:1], args.seed, args.corrupt, *res[1:], link)
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
