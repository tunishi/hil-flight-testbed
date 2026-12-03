"""
WCET kampanyası: kayıtlı uçuşların ham sensör akışı karttan kilitli adımla
geçirilir, her tikte otopilot adımının süresi (aktüatör ap_cyc, DWT) toplanır.

Neden ayrı bir koşu: serbest koşumlu tek bir uçuş otopilotun yalnız o uçuşta
geçtiği kod yollarını görür. WCET'in "en kötü durum" iddiası için kart, farklı
olaylardan geçen kayıtların tamamını (hizalama, devreye alma, adımlar, arızalar:
IMU donması, jiro doygunluğu, devrilme, GPS kaybı...) aynı firmware'le koşar.
Kilitli adım zamanlamayı etkilemez: ap_cyc yalnız autopilot_fill'i sayar.
FlightGear gerekmez. Bulunan değer gözlenen WCET'tir, statik analiz değil.

Kart otopilot firmware'iyle ve kayıtların uçağıyla derlenmiş olmalı
(firmware/platformio.ini custom_aircraft). Kart seq 0 görünce kendini sıfırlar.

Kullanım:
  python firmware/tools/wcet_kampanya.py data/hil/a.csv data/sil/b.csv ...
  python firmware/tools/wcet_kampanya.py --kampanya data/kampanya/20261130_002950_rascal110_hil
  python firmware/tools/wcet_kampanya.py --ozet data/zamanlama/wcet_<ad>.csv   # kartsız, yalnız özet
Çıktı: data/zamanlama/wcet_<ad>.csv (kayıt, tik, ap_us, compute_us) + .md + .png

Her kaydın ilk satırı WCET'e girmez: kart seq'in geriye gittiğini görüp o tikte
autopilot_reset() çağırır (yeni koşu); bu uçuş adımı değil, koşu başına bir kez
olan bir iştir ve ayrı satırda verilir.
"""
import argparse
import csv
import math
import os
import sys
import time

import numpy as np
import pandas as pd

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.dirname(__file__))

import icd  # noqa: E402
from bridge.mcu_link import McuLink  # noqa: E402
from hil_parity import sensor_from_row  # noqa: E402

TIMEOUT_S = 0.5
MCU_HZ = 96_000_000
BUDGET_US = 10_000.0


def kampanya_kayitlari(d):
    s = pd.read_csv(os.path.join(d, "sonuc.csv"))
    return list(dict.fromkeys(s["kayit"]))


def ucak_of(path):
    with open(path, encoding="utf-8") as f:
        h = f.readline()
    return h.split("ucak=")[1].split()[0] if "ucak=" in h else "c172p"


def run_one(link, path):
    d = pd.read_csv(path, comment="#")
    ap_us, comp_us, ticks = [], [], []
    lost = 0
    prev = (0.0, 0.0, 0.0, 0)
    prev_ctl = (0.0, 0.0, 0.0, 0.0)
    for k, r in enumerate(d.itertuples(index=False)):
        # hedefler sil_fly'daki gibi bir tik geriden (hil_parity ile aynı)
        cmd = icd.Command(alt=prev[0], heading=prev[1], airspeed=prev[2], ctl0=prev_ctl, engaged=prev[3])
        m = sensor_from_row(r, k)
        act, _ = link.exchange_frame(icd.encode(cmd) + icd.encode(m), k, TIMEOUT_S)
        if act is None:
            lost += 1
        else:
            link.wait_telemetry(k, time.perf_counter() + TIMEOUT_S)
            ap_us.append(act.ap_cyc / MCU_HZ * 1e6)
            comp_us.append(act.compute_cyc / MCU_HZ * 1e6)
            ticks.append(int(r.tick))
        tgt = (float(r.tgt_alt), float(r.tgt_hdg), float(r.tgt_spd), int(r.engaged))
        prev_ctl = (float(r.ail), float(r.ele), float(r.rud), float(r.thr))
        # NaN hedef (kestirimsiz tik) karta gitmesin
        prev = tgt if all(not (isinstance(x, float) and math.isnan(x)) for x in tgt) else prev
    return np.array(ticks), np.array(ap_us), np.array(comp_us), lost


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("kayit", nargs="*")
    ap.add_argument("--kampanya", help="data/kampanya/<klasör>: sonuc.csv'deki kayıtlar")
    ap.add_argument("--ad", help="çıktı adı")
    ap.add_argument("--port")
    ap.add_argument("--ozet", help="kartı koşturmadan, kayıtlı wcet_*.csv'den özet")
    args = ap.parse_args()
    if args.ozet:
        base = os.path.splitext(os.path.abspath(args.ozet))[0]
        report(pd.read_csv(args.ozet), os.path.basename(base)[len("wcet_"):], base)
        return
    paths = list(args.kayit)
    if args.kampanya:
        paths += [os.path.join(REPO, p) for p in kampanya_kayitlari(args.kampanya)]
    if not paths:
        ap.error("kayıt ya da --kampanya ver")
    paths = [os.path.abspath(p) for p in paths]
    ucaklar = {ucak_of(p) for p in paths}
    if len(ucaklar) != 1:
        sys.exit(f"kayıtlar farklı uçaklardan: {ucaklar}; kart tek uçakla derlenir")
    name = args.ad or (os.path.basename(os.path.normpath(args.kampanya)) if args.kampanya
                       else os.path.splitext(os.path.basename(paths[0]))[0])
    out_dir = os.path.join(REPO, "data", "zamanlama")
    os.makedirs(out_dir, exist_ok=True)
    base = os.path.join(out_dir, f"wcet_{name}")
    print(f"uçak: {ucaklar.pop()} — kart aynı uçakla derlenmiş olmalı")

    rows = []
    with McuLink(args.port) as link:
        print(f"kart: {link.port}")
        for p in paths:
            rel = os.path.relpath(p, REPO).replace(os.sep, "/")
            t0 = time.perf_counter()
            tk, apu, cu, lost = run_one(link, p)
            print(f"  {rel}: {len(apu)} tik {time.perf_counter() - t0:.0f} s, kayıp {lost}")
            rows += [(rel, int(t), a, c) for t, a, c in zip(tk, apu, cu)]
    with open(base + ".csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["kayit", "tick", "ap_us", "compute_us"])
        w.writerows(rows)
    report(pd.read_csv(base + ".csv"), name, base)


def report(df, name, base):
    first = df.groupby("kayit", sort=False).head(1).index
    reset = df.loc[first]
    st = df.drop(index=first)
    apu, cu = st["ap_us"].to_numpy(), st["compute_us"].to_numpy()
    w = st.loc[st["ap_us"].idxmax()]
    L = [f"# WCET kampanyası: {name}", "",
         "Kilitli adım, kart STM32F411 @ 96 MHz, DWT. ap = yalnız otopilot adımı (kestirim + kontrol); "
         "her kaydın ilk tiki (kartın koşu başı sıfırlaması) hariç.", "",
         "| kayıt | tik | ap medyan [µs] | ap p99,9 | ap max | en kötü tik |", "|---|---|---|---|---|---|"]
    for k, g in st.groupby("kayit", sort=False):
        a = g["ap_us"].to_numpy()
        L.append(f"| {k} | {len(a)} | {np.median(a):.1f} | {np.percentile(a, 99.9):.1f} | {a.max():.1f} | "
                 f"{int(g['tick'].iloc[int(np.argmax(a))])} |")
    L += ["", f"**Toplam {len(apu)} tik, {len(reset)} kayıt.** ap: medyan {np.median(apu):.1f} / "
              f"p99 {np.percentile(apu, 99):.1f} / p99,9 {np.percentile(apu, 99.9):.1f} / "
              f"**max {apu.max():.1f} µs** (bütçenin %{apu.max() / BUDGET_US * 100:.2f}'i), "
              f"en kötüsü {w['kayit']} tik {int(w['tick'])}.",
          f"Koşu başı sıfırlama + ilk adım: {reset['ap_us'].min():.1f}–{reset['ap_us'].max():.1f} µs.",
          f"Çerçeve tamam → cevap hazır (USB + çözme + otopilot): medyan {np.median(cu):.1f} / "
          f"max {cu.max():.1f} µs."]
    text = "\n".join(L)
    open(base + ".md", "w", encoding="utf-8").write(text + "\n")
    print("\n" + text)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 4.5))
    ax.hist(apu, bins=200, color="#3b6ea8", log=True)
    ax.axvline(apu.max(), color="#c0392b", ls="--", lw=1)
    ax.set_xlabel("otopilot adımı, kartta [µs]")
    ax.set_ylabel("tik sayısı (log)")
    ax.set_title(f"WCET kampanyası ({len(reset)} kayıt, {len(apu)} tik): "
                 f"medyan {np.median(apu):.1f}, max {apu.max():.1f} µs")
    fig.tight_layout()
    fig.savefig(base + ".png", dpi=130)
    print(f"\ncikti: {os.path.relpath(base, REPO)}.csv / .md / .png")


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    main()
