"""
USB CDC zamanlama ölçümü — donanım spike'ı, adım 2-3.

Karttaki echo firmware'ine paket yollar ve iki taraftan ölçer:

  PC tarafı   : gidiş-dönüş süresi (RTT). HIL döngüsünde köprü ile kart
                arasındaki haberleşme maliyeti (kartın hesap süresi hariç).
  Kart tarafı : kart her paketin geliş anını kendi DWT çevrim sayacıyla
                damgalar ve cevabın içine yazar (bkz. firmware/src/main.c):
                  - paketler arası süre -> kartın gördüğü döngü periyodu (jitter)
                  - geliş -> cevap hazır süresi -> kartın tepki süresi

İki mod:
  pingpong : paket yolla, cevabı al, hemen sonrakini yolla. Saf gecikme.
  100hz    : her 10 ms'de bir paket (busy-wait ile). Gerçek döngü temposu;
             bir cevap 10 ms'yi aşarsa "kaçırılan deadline" sayılır.

Kullanım:
  python usb_rtt.py                       # 100hz, 48 bayt, 2000 paket
  python usb_rtt.py --mode pingpong -n 5000
  python usb_rtt.py -n 60000              # 10 dakika

Çıktı: ../../data/spike/ altına CSV (ham ölçüm) + PNG (grafik).
"""
import argparse
import csv
import gc
import os
import sys
import time
from datetime import datetime

import numpy as np
import serial
import serial.tools.list_ports

VID, PID = 0x0483, 0x5740  # firmware/src/usbd_desc.c ile aynı
MCU_HZ = 96_000_000        # firmware SYSCLK; DWT bu hızda sayar
PERIOD_S = 0.010           # 100 Hz
DATA_DIR = os.path.join(os.path.dirname(__file__), "..", "..", "data", "spike")


def find_port():
    for p in serial.tools.list_ports.comports():
        if p.vid == VID and p.pid == PID:
            return p.device
    sys.exit("Kart bulunamadi (VID 0483, PID 5740). USB-C kablosu takili mi, "
             "veri kablosu mu (sadece sarj kablosu olmasin)?")


def make_payload(seq, size):
    # [0..3] sıra no, [4..11] kartın dolduracağı alan, [12..] sıra numarasından
    # türetilmiş desen: yanlış veya karışmış bir cevap içerikten yakalanır.
    head = seq.to_bytes(4, "little")
    body = bytes((seq + i) & 0xFF for i in range(size - 12))
    return head + bytes(8) + body


def run(ser, mode, n, size, warmup):
    send_t = np.zeros(n)
    rtt = np.zeros(n)
    mcu_period = np.zeros(n, dtype=np.int64)  # çevrim
    mcu_react = np.zeros(n, dtype=np.int64)   # çevrim
    bad = 0
    timeouts = 0

    ser.reset_input_buffer()
    next_t = time.perf_counter()
    for k in range(-warmup, n):
        seq = k + warmup
        pkt = make_payload(seq, size)

        if mode == "100hz":
            next_t += PERIOD_S
            while time.perf_counter() < next_t - PERIOD_S:
                pass

        t0 = time.perf_counter()
        ser.write(pkt)
        reply = ser.read(size)
        t1 = time.perf_counter()

        if k >= 0:
            send_t[k] = t0
            rtt[k] = t1 - t0
            if len(reply) < size:
                timeouts += 1
                mcu_period[k] = mcu_react[k] = -1
                ser.reset_input_buffer()
            elif reply[:4] != pkt[:4] or reply[12:] != pkt[12:]:
                bad += 1
                mcu_period[k] = mcu_react[k] = -1
            else:
                mcu_period[k] = int.from_bytes(reply[4:8], "little")
                mcu_react[k] = int.from_bytes(reply[8:12], "little")

        if mode == "100hz":
            while time.perf_counter() < next_t:
                pass

    return send_t, rtt, mcu_period, mcu_react, bad, timeouts


def stats_line(name, x, unit):
    return (f"  {name:<22} min {x.min():8.3f}  medyan {np.median(x):8.3f}  "
            f"p99 {np.percentile(x, 99):8.3f}  max {x.max():8.3f}  {unit}")


def report(mode, size, send_t, rtt, mcu_period, mcu_react, bad, timeouts):
    rtt_ms = rtt * 1e3
    ok = mcu_period >= 0
    ok[0] = False  # ilk paketin "öncesi" ısınma paketi; dahil, ama sade tutmak için atla
    per_ms = mcu_period[ok] / MCU_HZ * 1e3
    react_us = mcu_react[ok] / MCU_HZ * 1e6
    missed = int(np.sum(rtt_ms > PERIOD_S * 1e3))

    print(f"\nmod={mode}  paket={size} B  n={len(rtt_ms)}")
    print(stats_line("PC: gidis-donus", rtt_ms, "ms"))
    print(stats_line("Kart: paket periyodu", per_ms, "ms"))
    print(stats_line("Kart: tepki suresi", react_us, "us"))
    if mode == "100hz":
        dev_us = (per_ms - PERIOD_S * 1e3) * 1e3
        print(f"  periyot sapmasi (jitter): std {dev_us.std():.1f} us, "
              f"en buyuk |sapma| {np.abs(dev_us).max():.1f} us")
        # Saat çapraz kontrolü: PC'nin perf_counter'ı ile kartın kristali aynı
        # süreyi ölçmeli. Fark ppm düzeyinde olmalı; büyükse MCU_HZ yanlıştır.
        pc_span = send_t[-1] - send_t[1]
        mcu_span = mcu_period[2:][mcu_period[2:] >= 0].sum() / MCU_HZ
        if np.all(mcu_period[2:] >= 0):
            print(f"  saat capraz kontrolu: PC {pc_span:.4f} s, kart {mcu_span:.4f} s "
                  f"({(mcu_span / pc_span - 1) * 1e6:+.0f} ppm)")
    print(f"  10 ms'yi asan RTT: {missed}   bozuk cevap: {bad}   zaman asimi: {timeouts}")

    os.makedirs(DATA_DIR, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    base = os.path.join(DATA_DIR, f"link_timing_{mode}_{size}B_{stamp}")

    with open(base + ".csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["seq", "t_send_s", "rtt_ms", "mcu_period_cyc", "mcu_react_cyc"])
        t_rel = send_t - send_t[0]
        for i in range(len(rtt_ms)):
            w.writerow([i, f"{t_rel[i]:.6f}", f"{rtt_ms[i]:.4f}",
                        mcu_period[i], mcu_react[i]])

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print(f"  CSV: {base}.csv (matplotlib yok, grafik atlandi)")
        return

    fig, ax = plt.subplots(2, 2, figsize=(13, 8))
    blue, red, orange = "#2b6cb0", "#c53030", "#c05621"

    a = ax[0, 0]
    a.hist(rtt_ms, bins=100, color=blue)
    a.axvline(np.median(rtt_ms), color="k", ls="--", lw=1, label=f"medyan {np.median(rtt_ms):.3f} ms")
    a.axvline(np.percentile(rtt_ms, 99), color=orange, ls="--", lw=1,
              label=f"p99 {np.percentile(rtt_ms, 99):.3f} ms")
    a.set_yscale("log")
    a.set_xlabel("gidis-donus suresi [ms]")
    a.set_ylabel("paket sayisi")
    a.set_title(f"PC: USB gidis-donus (n={len(rtt_ms)})")
    a.legend()

    a = ax[0, 1]
    a.plot(send_t - send_t[0], rtt_ms, ".", ms=2, color=blue)
    a.axhline(PERIOD_S * 1e3, color=red, lw=1, label="10 ms (100 Hz butcesi)")
    a.set_xlabel("zaman [s]")
    a.set_ylabel("RTT [ms]")
    a.set_title("PC: zamana gore gidis-donus")
    a.legend()

    a = ax[1, 0]
    if mode == "100hz":
        dev_us = (per_ms - PERIOD_S * 1e3) * 1e3
        a.hist(dev_us, bins=150, color=blue)
        a.set_xlabel("periyot sapmasi [us]  (0 = tam 10 ms)")
        a.set_title(f"Kart: paket periyodu jitter'i (std {dev_us.std():.1f} us)")
    else:
        a.hist(per_ms, bins=150, color=blue)
        a.set_xlabel("paketler arasi sure [ms]")
        a.set_title("Kart: paketler arasi sure")
    a.set_yscale("log")
    a.set_ylabel("paket sayisi")

    a = ax[1, 1]
    a.hist(react_us, bins=100, color=blue)
    a.set_yscale("log")
    a.set_xlabel("gelis -> cevap hazir [us]")
    a.set_ylabel("paket sayisi")
    a.set_title(f"Kart: tepki suresi (medyan {np.median(react_us):.2f} us)")

    fig.suptitle(f"USB CDC zamanlama — mod {mode}, {size} B paket, "
                 f"{datetime.now().strftime('%Y-%m-%d %H:%M')}")
    fig.tight_layout()
    fig.savefig(base + ".png", dpi=130)
    print(f"  kayit: {base}.csv / .png")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["100hz", "pingpong"], default="100hz")
    ap.add_argument("-n", type=int, default=2000, help="olculecek paket sayisi")
    ap.add_argument("--size", type=int, default=48,
                    help="paket boyu (bayt, 13..63). ICD henuz yok; 48 B tahmini sensor paketi")
    ap.add_argument("--warmup", type=int, default=50)
    ap.add_argument("--port", default=None)
    args = ap.parse_args()
    if not 13 <= args.size <= 63:
        sys.exit("--size 13..63 arasinda olmali (firmware tek USB paketi echo ediyor)")

    port = args.port or find_port()
    print(f"port: {port}")
    with serial.Serial(port, 921600, timeout=0.1) as ser:
        gc.disable()  # ölçüm sırasında çöp toplayıcı duraklaması olmasın
        try:
            res = run(ser, args.mode, args.n, args.size, args.warmup)
        finally:
            gc.enable()
    report(args.mode, args.size, *res)


if __name__ == "__main__":
    main()
