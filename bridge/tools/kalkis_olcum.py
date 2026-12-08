"""
Kalkış ölçümü (SIL tezgâhı, otopilot değil): uçak pist başında, yerde.

Amaç, kalkış durum makinesini karta yazmadan önce uçağın yerdeki davranışını
ölçmek: kalkış hızı, koşu mesafesi, kuyruk tekerleği + rudder ile yön tutma,
pist ekseninden sapma. Kumandaları gerçek durumdan (FlightGear) tezgâh üretir;
test edilen yazılımın parçası değildir.

Fazlar:
  BEKLE   -> gaz 0
  RAMPA   -> gaz 0,001'den saniyede 10 kat artar (aşağıdaki "pervane darbesi")
  KOSU    -> tam gaz (--gaz), rudder pist yönünü ve eksenini tutar, kanatlar düz
  DONME   -> hava hızı >= --vr: elevator pitch'i --pitch'e götürür
  TIRMANIS-> yerden ayrıldı (irtifa > +1 m); yön aileronla (yatış), rudder
             --rudder-havada ile yerdeki yasayla sürer, yoksa 0
  BITTI   -> irtifa > --bitis-irtifa: kanat düz, gaz düz uçuş gazı, birkaç s sonra çık
  IPTAL   -> yerdeyken |yön hatası| > 30° ya da |eksen sapması| > 25 m: gaz 0

Pervane darbesi (2026-12-08): JSBSim'in elektrik motoru + pervane modelinde
tork = güç / ω, pervane dururken bölen 1 alınır. Rascal'ın pervane eylemsizliği
çok küçük (Ixx 0,00085 slug·ft²) olduğu için dururken gaz 0,1 verilince tek
FDM adımında pervane ~15 000 rpm'e fırlıyor (tam gaz ~7150), itki darbesi uçağı
0,1 s'de 4,6 m/s'ye (gaz 0,4'te 0,5 s'de 19 m/s'ye, burun 40° yukarı) atıyordu.
Gazı 0,001'den üstel açmak her adımdaki devir artışını devrin yanında küçük tutar.

Kullanım (FlightGear önce pistte açık olmalı: start_fg.py --ucak rascal110 --pist 03R):
  python bridge/tools/kalkis_olcum.py
  python bridge/tools/kalkis_olcum.py --vr 12 --pitch 8 --yon-kp 2 --yon-kd 0.3
Kayıt: data/kalkis/kalkis_<uçak>_<zaman>.csv, .txt (özet), .png
"""
import argparse
import csv
import math
import os
import sys
import time
from datetime import datetime

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, "flightgear"))

import aircraft  # noqa: E402
import engine_start  # noqa: E402
from bridge.fg_link import FgLink  # noqa: E402
from bridge.transform import truth_from_fg  # noqa: E402
from start_fg import RUNWAYS  # noqa: E402

KT = 0.514444
FT = 0.3048
R_EARTH = 6371000.0
HZ = 100.0


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def clamp(x, lim):
    return max(-lim, min(lim, x))


def runway_axis(name):
    lat1, lon1, lat2, lon2 = RUNWAYS[name]
    dn = math.radians(lat2 - lat1) * R_EARTH
    de = math.radians(lon2 - lon1) * R_EARTH * math.cos(math.radians(lat1))
    return lat1, lon1, math.atan2(de, dn), math.hypot(dn, de)


def along_cross(lat, lon, lat0, lon0, hdg):
    """Pist eşiğine göre (boyuna, yanal) [m]; yanal + = eksenin sağı."""
    dn = math.radians(lat - lat0) * R_EARTH
    de = math.radians(lon - lon0) * R_EARTH * math.cos(math.radians(lat0))
    c, s = math.cos(hdg), math.sin(hdg)
    return dn * c + de * s, -dn * s + de * c


def fg_reset():
    s = engine_start.connect()
    engine_start.read_all(s, wait=0.5)
    s.sendall(b"run reset\r\n")
    s.close()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--ucak", default="rascal110", choices=aircraft.names())
    p.add_argument("--pist", default="03R", choices=sorted(RUNWAYS))
    p.add_argument("--gaz", type=float, default=1.0, help="koşu gazı")
    p.add_argument("--vr", type=float, default=13.0, help="dönme hava hızı [m/s]")
    p.add_argument("--pitch", type=float, default=10.0, help="dönme/tırmanış pitch hedefi [°]")
    p.add_argument("--elev-kosu", type=float, default=0.0, help="koşuda sabit elevator (+ burun aşağı)")
    p.add_argument("--yon-kp", type=float, default=2.0, help="rudder / yön hatası [1/rad]")
    p.add_argument("--yon-kd", type=float, default=0.3, help="rudder / yaw hızı [s/rad]")
    p.add_argument("--eksen-k", type=float, default=0.02, help="yön düzeltmesi / eksen sapması [rad/m]")
    p.add_argument("--rudder-isaret", type=float, default=1.0, choices=(1.0, -1.0),
                   help="+1: rudder + burnu sağa çevirir")
    p.add_argument("--rudder-havada", action="store_true",
                   help="tirmanista da rudder yon tutar (motor torkunun burnu sola cevirmesine karsi)")
    p.add_argument("--bitis-irtifa", type=float, default=60.0, help="pistten yükseklik [m], ölçüm biter")
    p.add_argument("--sure", type=float, default=90.0, help="en uzun süre [s]")
    p.add_argument("--reset-yok", action="store_true", help="FG'yi sıfırlama (uçak zaten pist başında)")
    p.add_argument("--not", dest="note", default="", help="kayda düşülecek kısa not")
    args = p.parse_args()

    ac = aircraft.load(args.ucak)
    b = ac.bench
    lat0, lon0, rwy_hdg, rwy_len = runway_axis(args.pist)

    if not args.reset_yok:
        print("FlightGear sifirlaniyor (pist basi)...")
        fg_reset()
        time.sleep(12)   # reset + uçağın yere oturması

    fg = FgLink()
    st = None
    t_wait = time.time()
    while st is None:
        st = fg.latest()
        if time.time() - t_wait > 10:
            raise SystemExit("HATA: FlightGear'dan durum gelmiyor (UDP 5500)")
        time.sleep(0.05)
    alt0 = st["altitude_ft"] * FT
    a0, c0 = along_cross(st["latitude_deg"], st["longitude_deg"], lat0, lon0, rwy_hdg)
    gs0 = math.hypot(st["v_north_fps"], st["v_east_fps"]) * FT
    if gs0 > 0.5:
        raise SystemExit(f"HATA: ucak duruyor olmali, yer hizi {gs0:.1f} m/s (FG'yi sifirla)")
    print(f"Pist {args.pist}: yon {math.degrees(rwy_hdg):.2f}°, uzunluk {rwy_len:.0f} m; "
          f"ucak esikten {a0:.0f} m ileride, eksenin {c0:+.1f} m yaninda, yon {st['heading_deg']:.1f}°")

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = os.path.join(REPO, "data", "kalkis")
    os.makedirs(out_dir, exist_ok=True)
    base = os.path.join(out_dir, f"kalkis_{ac.name}_{stamp}")
    cols = ["t", "faz", "ias", "gs", "along", "cross", "hdg_deg", "hdg_err_deg", "roll_deg", "pitch_deg",
            "p_dps", "q_dps", "r_dps", "h", "vz", "ail", "ele", "rud", "thr"]
    rows = []

    phase = "RAMPA"
    t0 = time.time()
    t_full = t_rot = t_lift = t_end = None
    a_full = a_lift = None
    v_lift = None
    max_cross = max_herr = 0.0
    abort_why = ""
    next_tick = t0
    while True:
        now = time.time()
        if now < next_tick:
            time.sleep(max(0.0, next_tick - now - 0.001))
            continue
        next_tick += 1.0 / HZ
        t = now - t0
        s = fg.latest()
        if s is not None:
            st = s
        tr = truth_from_fg(st)
        roll, pitch, yaw = tr.euler
        pr, qr, rr = tr.gyro
        ias = st["airspeed_kt"] * KT
        gs = math.hypot(st["v_north_fps"], st["v_east_fps"]) * FT
        along, cross = along_cross(st["latitude_deg"], st["longitude_deg"], lat0, lon0, rwy_hdg)
        h = st["altitude_ft"] * FT - alt0
        vz = -st["v_down_fps"] * FT

        # Yön hedefi: pist yönü, eksenden sapınca eksene doğru biraz kır.
        hdg_tgt = rwy_hdg + clamp(-args.eksen_k * cross, math.radians(10))
        herr = wrap(hdg_tgt - yaw)
        lim = b["level_max"]

        # Faz geçişleri
        if phase == "RAMPA":
            thr = min(args.gaz, 0.001 * 10 ** (t / 1.0))
            if thr >= args.gaz:
                phase, t_full, a_full = "KOSU", t, along
        else:
            thr = args.gaz
        if phase == "KOSU" and ias >= args.vr:
            phase, t_rot = "DONME", t
        if phase in ("KOSU", "DONME") and h > 1.0:
            phase, t_lift, a_lift, v_lift = "TIRMANIS", t, along, ias
        if phase == "TIRMANIS" and h > args.bitis_irtifa:
            phase, t_end = "BITTI", t
        on_ground = phase in ("RAMPA", "KOSU", "DONME")
        if on_ground:
            max_cross = max(max_cross, abs(cross))
            max_herr = max(max_herr, abs(math.degrees(wrap(rwy_hdg - yaw))))
            if abs(math.degrees(wrap(rwy_hdg - yaw))) > 30 or abs(cross) > 25:
                abort_why = f"yon hatasi {math.degrees(wrap(rwy_hdg - yaw)):+.1f}°, eksen {cross:+.1f} m"
                phase = "IPTAL"

        # Kumandalar
        if on_ground or (phase == "TIRMANIS" and args.rudder_havada):
            rud = clamp(args.rudder_isaret * (args.yon_kp * herr - args.yon_kd * rr), 1.0)
            ail = clamp(b["level_roll_kp"] * (0.0 - roll) - b["level_p_kd"] * pr, lim)
        if not on_ground:
            if not (phase == "TIRMANIS" and args.rudder_havada):
                rud = 0.0
            rmax = math.radians(b.get("level_roll_max_deg", 15.0))
            roll_cmd = clamp(b.get("level_hdg_kp", 1.0) * herr, rmax) if phase == "TIRMANIS" else 0.0
            ail = clamp(b["level_roll_kp"] * (roll_cmd - roll) - b["level_p_kd"] * pr, lim)
        if phase in ("RAMPA", "KOSU"):
            ele = args.elev_kosu
        elif phase in ("DONME", "TIRMANIS"):
            ele = clamp(-(b["level_pitch_kp"] * (math.radians(args.pitch) - pitch) - b["level_q_kd"] * qr), lim)
        elif phase == "BITTI":
            ele = clamp(-(b["level_pitch_kp"] * (math.radians(b["level_pitch_deg"]) - pitch)
                          - b["level_q_kd"] * qr), lim)
            thr = b.get("level_throttle", 0.4)
        else:  # IPTAL
            ele, thr, rud, ail = 0.0, 0.0, 0.0, 0.0
        fg.send_controls(ail, ele, rud, thr)

        rows.append([round(t, 3), phase, ias, gs, along, cross, math.degrees(yaw), math.degrees(herr),
                     math.degrees(roll), math.degrees(pitch), math.degrees(pr), math.degrees(qr),
                     math.degrees(rr), h, vz, ail, ele, rud, thr])
        if len(rows) % 50 == 0:
            print(f"t={t:5.1f} {phase:8s} ias={ias:5.1f} gs={gs:5.1f} boy={along:6.0f} yan={cross:+5.1f} "
                  f"yonhata={math.degrees(herr):+5.1f} pitch={math.degrees(pitch):5.1f} h={h:5.1f} rud={rud:+.2f}")

        if phase == "IPTAL" or (t_end is not None and t - t_end > 3.0) or t > args.sure:
            break

    for _ in range(20):
        fg.send_controls(0.0, 0.0, 0.0, 0.0 if phase == "IPTAL" else b.get("level_throttle", 0.4))
        time.sleep(0.02)
    fg.close()

    with open(base + ".csv", "w", newline="", encoding="utf-8") as f:
        f.write(f"# ucak={ac.name} pist={args.pist} pist_yon_deg={math.degrees(rwy_hdg):.3f} "
                f"args={vars(args)}\n")
        w = csv.writer(f)
        w.writerow(cols)
        w.writerows(rows)

    lines = [f"Kalkis olcumu {stamp}  ucak {ac.name}  pist {args.pist}",
             f"  ayar: gaz {args.gaz}, Vr {args.vr} m/s, pitch {args.pitch}°, elev_kosu {args.elev_kosu}, "
             f"yon kp/kd {args.yon_kp}/{args.yon_kd}, eksen_k {args.eksen_k}, rudder isaret {args.rudder_isaret:+.0f}, "
             f"rudder havada {'acik' if args.rudder_havada else 'kapali'}"]
    if args.note:
        lines.append(f"  not: {args.note}")
    if phase == "IPTAL":
        lines.append(f"  IPTAL (yerde): {abort_why}")
    if t_full is not None:
        lines.append(f"  tam gaz: {t_full:.1f} s")
    if t_rot is not None:
        lines.append(f"  Vr'ye varis: tam gazdan {t_rot - t_full:.1f} s sonra")
    if t_lift is not None:
        lines.append(f"  yerden ayrilma (+1 m): tam gazdan {t_lift - t_full:.1f} s, koşu {a_lift - a_full:.0f} m, "
                     f"hava hizi {v_lift:.1f} m/s")
    lines.append(f"  yerde en buyuk eksen sapmasi {max_cross:.2f} m, en buyuk yon hatasi {max_herr:.2f}°")
    if t_end is not None:
        lines.append(f"  +{args.bitis_irtifa:.0f} m: tam gazdan {t_end - t_full:.1f} s")
    summary = "\n".join(lines)
    print(summary)
    with open(base + ".txt", "w", encoding="utf-8") as f:
        f.write(summary + "\n")
    plot(rows, cols, base + ".png", summary.splitlines()[0])
    print(f"Kayit: {base}.csv / .txt / .png")


def plot(rows, cols, path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    c = {k: [r[i] for r in rows] for i, k in enumerate(cols)}
    fig, ax = plt.subplots(5, 1, figsize=(10, 12), sharex=True)
    ax[0].plot(c["t"], c["ias"], label="hava hızı")
    ax[0].plot(c["t"], c["gs"], label="yer hızı")
    ax[0].set_ylabel("m/s")
    ax[1].plot(c["t"], c["hdg_err_deg"], label="yön hatası [°]")
    ax[1].plot(c["t"], c["cross"], label="eksen sapması [m]")
    ax[2].plot(c["t"], c["pitch_deg"], label="pitch [°]")
    ax[2].plot(c["t"], c["roll_deg"], label="yatış [°]")
    ax[3].plot(c["t"], c["h"], label="pistten yükseklik [m]")
    for k in ("rud", "ele", "ail", "thr"):
        ax[4].plot(c["t"], c[k], label=k)
    ax[4].set_xlabel("t [s]")
    for a in ax:
        a.grid(alpha=0.3)
        a.legend(loc="upper left", fontsize=8)
    ax[0].set_title(title)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    main()
