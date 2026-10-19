"""
Canlı zincir: FlightGear -> transform -> sensör hata modelleri -> ICD -> kart.

Köprünün ilk uçtan uca hâli (otopilot henüz yok). Her 100 Hz tikte:
  1. FlightGear'ın en son durumunu alır (bridge/fg_link)
  2. ideal sensör değerlerini türetir (bridge/transform)
  3. üzerine hata bindirir (bridge/sensors, tek seed)
  4. ICD sensör paketini karta yollar, cevabı bekler (bridge/mcu_link)
  5. kart loopback modunda: cevaptaki toplamlar yolladığımız GÜRÜLTÜLÜ
     değerlerden hesaplanıp bit bit karşılaştırılır -> kart tam olarak
     bizim ürettiğimiz bozuk veriyi almış mı?
  6. telemetriyi localhost UDP 5600'e yayınlar (bridge/tools/live_view.py dinler)

Uçağa kumanda YOLLAMAZ (kart henüz otopilot değil); FlightGear'da yoke,
klavye veya fareyle uçulur. --kumanda verilirse transform_check'teki küçük
aileron/elevator darbe dizisi yollanır.

Önce: flightgear/start_hil_havada.bat, kart USB-C ile takılı (loopback firmware).
Kullanım:
  python bridge/tools/chain_demo.py                 # q tuşu (veya Ctrl+C) ile bitir
  python bridge/tools/chain_demo.py --sure 60 --seed 7
  python bridge/tools/chain_demo.py --kart-yok      # kart olmadan, yalnız FG + sensörler
Çıktı: data/chain/ altına ham kayıt (CSV, seed başlıkta) + grafik (PNG).
"""
import argparse
import csv
import gc
import json
import math
import msvcrt
import os
import signal
import socket
import sys
import time
from datetime import datetime

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, "firmware", "tools"))

import icd  # noqa: E402
from bridge.fg_link import FgLink  # noqa: E402
from bridge.sensors import TICK_HZ, SensorSuite  # noqa: E402
from bridge.transform import G0, truth_from_fg  # noqa: E402
from bridge.transform.kinematics import isa_altitude  # noqa: E402

DATA_DIR = os.path.join(REPO, "data", "chain")
PERIOD_S = 1.0 / TICK_HZ
MCU_HZ = 96_000_000
TELEM_ADDR = ("127.0.0.1", 5600)
RHO0 = 1.225  # kg/m^3, deniz seviyesi: pitot'tan gösterge hava hızı

COLS = ["tick", "t_wall", "fg_t_sim",
        "p_true", "q_true", "r_true", "p_meas", "q_meas", "r_meas",
        "ax_true", "ay_true", "az_true", "ax_meas", "ay_meas", "az_meas",
        "mx_true", "my_true", "mz_true", "mx_meas", "my_meas", "mz_meas",
        "baro_true_pa", "baro_meas_pa", "pitot_true_pa", "pitot_meas_pa",
        "lat_true", "lon_true", "alt_true", "lat_meas", "lon_meas", "alt_gps",
        "roll", "pitch", "heading", "airspeed",
        "card_ok", "rtt_ms", "card_compute_us", "card_rx_errors"]


def wait_fg(fg):
    print("FlightGear bekleniyor (UDP 5500)...")
    t_wait = time.perf_counter()
    while (st := fg.latest()) is None:
        if time.perf_counter() - t_wait > 15:
            sys.exit("15 s icinde durum gelmedi. flightgear/start_hil_havada.bat calisiyor mu?")
        time.sleep(0.01)
    return st


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sure", type=float, default=0.0, help="kayit suresi [s], 0 = Ctrl+C'ye kadar")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--kart-yok", action="store_true", help="karta yollama, yalniz FG + sensor modelleri")
    ap.add_argument("--kumanda", action="store_true", help="transform_check'in aileron/elevator darbe dizisini yolla")
    ap.add_argument("--port", default=None)
    ap.add_argument("--ciz", metavar="CSV", help="kosma, yalniz bu kayittan grafigi yeniden ciz")
    args = ap.parse_args()
    if args.ciz:
        replot(args.ciz)
        return

    command_at = None
    if args.kumanda:
        from bridge.tools.transform_check import command_at

    link = None
    if not args.kart_yok:
        from bridge.mcu_link import McuLink
        from icd_loopback import check
        link = McuLink(args.port)
        print(f"kart: {link.port}")

    suite = SensorSuite(args.seed)
    telem = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rows = []
    skipped = 0
    fg = FgLink()
    try:
        st = wait_fg(fg)
        print(f"Akis geldi. seed={args.seed}. "
              + ("Bitirmek icin bu pencerede q tusuna bas." if args.sure <= 0 else f"{args.sure:.0f} s kayit."))
        print("Canli grafik icin baska bir terminalde: python bridge/tools/live_view.py")
        gc.disable()
        t0 = time.perf_counter()
        next_t = t0 + PERIOD_S
        tick = 0
        while args.sure <= 0 or tick * PERIOD_S < args.sure:
            now = time.perf_counter()
            if now > next_t:
                # Geç kaldık: kaçırılan tikler ATLANIR (Karar 7), ızgaraya yeniden otur.
                miss = math.floor((now - next_t) / PERIOD_S) + 1
                skipped += miss
                next_t += miss * PERIOD_S
                tick += miss

            # Paket tikten ÖNCE hazırlanır; tik anında yalnız yazma yapılır.
            new = fg.latest()
            if new is not None:
                st = new
            tr = truth_from_fg(st)
            m = suite.step(tr, tick)
            frame = icd.encode(m)

            while time.perf_counter() < next_t:
                pass
            next_t += PERIOD_S

            if command_at is not None:
                ail, ele = command_at(tick * PERIOD_S)
                fg.send_controls(ail, ele, 0.0, 0.0)

            ok, rtt_ms, comp_us, rx_err = -1, -1.0, -1.0, -1
            if link is not None:
                act, rtt = link.exchange_frame(frame, m.seq, PERIOD_S)
                if act is None:
                    ok = 0   # kayıp: Karar 6, son komut korunur (burada komut yok)
                else:
                    ok = 1 if check(m, act) else 2   # 2 = cevap geldi ama içerik yanlış
                    rtt_ms = rtt * 1e3
                    comp_us = act.compute_cyc / MCU_HZ * 1e6
                    rx_err = act.rx_errors

            lat_m, lon_m = m.gps_lat_e7 * 1e-7, m.gps_lon_e7 * 1e-7
            row = [tick, now - t0, st["t_sim"], *tr.gyro, *m.gyro, *tr.accel, *m.accel,
                   *tr.mag, *m.mag, tr.baro_pa, m.baro_pa, tr.pitot_pa, m.pitot_pa,
                   tr.lat_deg, tr.lon_deg, tr.alt_m, lat_m, lon_m, m.gps_alt_m,
                   *np.degrees(tr.euler), tr.airspeed, ok, rtt_ms, comp_us, rx_err]
            rows.append(row)

            if tick % 2 == 0:   # görüntüleyiciye 50 Hz yeter
                telem.sendto(json.dumps({
                    "t": tick * PERIOD_S,
                    "p": [math.degrees(tr.gyro[0]), math.degrees(m.gyro[0])],
                    "az": [tr.accel[2] / G0, m.accel[2] / G0],
                    "alt": [tr.alt_m, isa_altitude(m.baro_pa), m.gps_alt_m, isa_altitude(tr.baro_pa)],
                    "ias": [tr.airspeed, math.sqrt(max(m.pitot_pa, 0.0) * 2 / RHO0)],
                    "roll": math.degrees(tr.euler[0]), "pitch": math.degrees(tr.euler[1]),
                    "ok": ok, "rtt": rtt_ms, "comp": comp_us,
                    "lost": link.timeouts if link else 0, "skipped": skipped,
                    "seed": args.seed,
                }).encode(), TELEM_ADDR)
            tick += 1
            if tick % 25 == 0 and msvcrt.kbhit() and msvcrt.getwch().lower() == "q":
                break
    except KeyboardInterrupt:
        pass
    finally:
        # Windows konsolunda Ctrl+C çoğu zaman birden fazla gelir; ikincisi kaydı
        # yazarken programı öldürmesin diye döngüden çıkınca yok sayılır.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        gc.enable()
        if args.kumanda:
            fg.send_controls(0.0, 0.0, 0.0, 0.0)
        dropped = fg.dropped
        fg.close()
        if link is not None:
            link.close()

    if not rows:
        return
    report(rows, args, skipped, dropped, link)


def report(rows, args, skipped, dropped, link):
    a = np.array(rows, dtype=float)
    c = {k: i for i, k in enumerate(COLS)}
    n = len(a)
    t = a[:, c["tick"]] * PERIOD_S
    dur = t[-1] - t[0]
    print(f"\n{n} tik, {dur:.1f} s, atlanan tik {skipped}, FG kuyrugunda atlanan satir {dropped}")

    def rms(x):
        return float(np.sqrt(np.mean(x ** 2)))

    p_err = np.degrees(a[:, c["p_meas"]] - a[:, c["p_true"]])
    az_err = (a[:, c["az_meas"]] - a[:, c["az_true"]]) / G0 * 1e3
    baro_alt = isa_altitude(a[:, c["baro_meas_pa"]])
    true_palt = isa_altitude(a[:, c["baro_true_pa"]])
    print(f"  gyro p hatasi      ort {p_err.mean():+.3f} deg/s   std {p_err.std():.3f} deg/s")
    print(f"  accel z hatasi     ort {az_err.mean():+.1f} mg     std {az_err.std():.1f} mg")
    print(f"  baro irtifa hatasi RMS {rms(baro_alt - true_palt):.2f} m")
    gps_n = np.radians(a[:, c["lat_meas"]] - a[:, c["lat_true"]]) * 6378137.0
    print(f"  GPS kuzey hatasi   RMS {rms(gps_n):.2f} m (0.2 s gecikme dahil)")

    if link is not None:
        ok = a[:, c["card_ok"]]
        got = ok >= 1
        rtt = a[got, c["rtt_ms"]]
        comp = a[got, c["card_compute_us"]]
        print(f"  kart: cevap {int(got.sum())}/{n}, icerik dogru {int((ok == 1).sum())}/{int(got.sum())}, "
              f"kayip {int((ok == 0).sum())}, gec gelip atilan {link.late}")
        if got.any():
            print(f"  gidis-donus medyan {np.median(rtt):.3f} ms  p99 {np.percentile(rtt, 99):.3f}  "
                  f"max {rtt.max():.3f} ms;  kart hesap max {comp.max():.1f} us")

    os.makedirs(DATA_DIR, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    base = os.path.join(DATA_DIR, f"chain_seed{args.seed}_{stamp}")
    with open(base + ".csv", "w", newline="") as f:
        f.write(f"# seed={args.seed} tick_hz={TICK_HZ} kart={'yok' if link is None else 'loopback'} "
                f"kumanda={'darbe' if args.kumanda else 'pilot'} params=bridge/sensors/params.yaml\n")
        w = csv.writer(f)
        w.writerow(COLS)
        w.writerows(rows)
    plot(a, args.seed, link is not None, base + ".png")
    print(f"  kayit: {os.path.relpath(base, REPO)}.csv / .png")


def plot(a, seed, with_card, png_path):
    c = {k: i for i, k in enumerate(COLS)}
    n = len(a)
    t = a[:, c["tick"]] * PERIOD_S
    dur = t[-1] - t[0]
    baro_alt = isa_altitude(a[:, c["baro_meas_pa"]])
    true_palt = isa_altitude(a[:, c["baro_true_pa"]])

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    true_c, meas_c, gps_c = "#c05621", "#2b6cb0", "#2f855a"
    fig, ax = plt.subplots(5, 1, figsize=(13, 15), sharex=True)
    x = ax[0]
    # Gürültü (~0.05 °/s) uçuştaki p'nin (onlarca °/s) yanında görünmez; hatayı çiz.
    # Turuncu bu grafikte hep "gerçek" demek; eksenler için turuncu kullanılmaz.
    # Hatanın kendisi gürültülü olduğu için her eksenin 1 s ortalaması (bias) kalın çizilir.
    k = TICK_HZ
    for ax_name, col in (("p", "#2b6cb0"), ("q", "#805ad5"), ("r", "#319795")):
        e = np.degrees(a[:, c[f"{ax_name}_meas"]] - a[:, c[f"{ax_name}_true"]])
        x.plot(t, e, color=col, lw=0.4, alpha=0.35)
        x.plot(t[k - 1:], np.convolve(e, np.ones(k) / k, "valid"), color=col, lw=2.2,
               label=f"{ax_name}: olcum - gercek (ince: ham, kalin: 1 s ortalama = bias)")
    x.axhline(0, color="k", lw=1.0, label="sifir = hatasiz sensor")
    x.set_ylabel("[°/s]")
    x.set_title("jiroskop hatasi = olcum - gercek  (bias: her eksenin sifirdan sabit kaymasi; etrafindaki titresim: gurultu)")
    x = ax[1]
    x.plot(t, a[:, c["az_meas"]] / G0, color=meas_c, lw=0.6, label="ivmeolcer olcumu")
    x.plot(t, a[:, c["az_true"]] / G0, color=true_c, lw=1.6, label="gercek (transform)")
    x.set_ylabel("f_z [g]")
    x.set_title("ozgul ivme, govde z")
    x = ax[2]
    x.plot(t, baro_alt, color=meas_c, lw=0.8, label="barometreden (gurultu + gecikme + suruklenme)")
    x.plot(t, a[:, c["alt_gps"]], color=gps_c, lw=1.2, drawstyle="steps-post", label="GPS (5 Hz, 0.2 s gecikme)")
    x.plot(t, a[:, c["alt_true"]], color=true_c, lw=1.6, label="gercek irtifa (MSL)")
    x.plot(t, true_palt, color="k", lw=1.0, ls="--",
           label="gercek basinc irtifasi (barometrenin hatasiz okuyacagi)")
    x.set_ylabel("irtifa [m]")
    x.set_title("irtifa — baro ile MSL arasindaki fark sensor hatasi degil, basinc ayari (QNH) farki")
    x = ax[3]
    ias = np.sqrt(np.clip(a[:, c["pitot_meas_pa"]], 0, None) * 2 / RHO0)
    x.plot(t, ias, color=meas_c, lw=0.8, label="pitot'tan (20 Hz)")
    x.plot(t, a[:, c["airspeed"]], color=true_c, lw=1.6, label="gercek")
    x.set_ylabel("hava hizi [m/s]")
    x.set_title("hava hizi")
    x = ax[4]
    x.plot(t, a[:, c["roll"]], label="roll")
    x.plot(t, a[:, c["pitch"]], label="pitch")
    x.set_ylabel("derece")
    x.set_xlabel("kopru zamani [s]")
    x.set_title("tutum (FlightGear, referans)")
    for x in ax:
        x.grid(alpha=0.3)
        x.legend(loc="upper right", fontsize=9)
    card = "kart yok" if not with_card else (
        f"kart: {int((a[:, c['card_ok']] == 1).sum())}/{n} paket bit bit dogru alindi")
    fig.suptitle(f"Canli zincir FlightGear -> transform -> sensor modelleri -> ICD -> STM32 — "
                 f"seed {seed}, {dur:.0f} s, {card}")
    fig.tight_layout()
    fig.savefig(png_path, dpi=110)


def replot(csv_path):
    """Kayıttan grafiği yeniden üretir (çizim değişince eski kayıtlar için)."""
    with open(csv_path) as f:
        header = f.readline()
    seed = int(header.split("seed=")[1].split()[0])
    a = np.genfromtxt(csv_path, delimiter=",", skip_header=2)
    plot(a, seed, "kart=loopback" in header, os.path.splitext(csv_path)[0] + ".png")
    print(f"cizildi: {os.path.splitext(csv_path)[0]}.png")


if __name__ == "__main__":
    main()
