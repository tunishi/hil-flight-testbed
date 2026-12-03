"""
Gerçek zamanlılık analizi (güz hedefi 4): jitter, WCET, kaçırılan deadline.

Serbest koşum HIL kaydından (data/hil/*.csv, sil_fly.py --hil) üç katmanın
zamanlamasını ayrı ayrı çıkarır. "Deadline" her katmanda başka anlama gelir:

  1. Köprü (PC, Python): tik çizelgedeki yerinde (t0 + (tick+1)·10 ms) başladı mı?
     - gecikme  = t_tick − çizelge                  (busy-wait'in kaçırdığı süre)
     - periyot  = ardışık iki tikin t_tick farkı     (PC tarafı jitter)
     - kaçırılan deadline = atlanan tik (n_skip): önceki tikin işi 10 ms'yi aştı,
       köprü aradaki tikleri atladı (Karar 7: art arda yollanmaz).
  2. Hat (USB CDC): sensör paketi yollandıktan sonra aktüatör cevabı aynı tik
     içinde (10 ms) geldi mi? rtt_ms = gidiş-dönüş. Kaçırılan = zaman aşımı
     (card_ok = 0 iken paket bilerek düşürülmemiş, bağlantı açık).
  3. Kart (STM32F411, DWT, 1 çevrim = 1/96 MHz):
     - card_period_us: ardışık iki sensör çerçevesinin karta tamamlanma arası.
       Kart pakete senkron çalıştığı için (Karar 6) bu, köprü + Windows USB
       yığınının jitter'ının kartta görülen hâli.
     - card_ap_us: yalnız otopilot adımı (kestirim + kontrol). WCET = bunun en
       kötüsü (gözlenen; statik analiz değil).
     - card_compute_us: çerçeve tamamlanmasından cevap hazır olana kadar
       (USB kütüphanesi + bayt bayt çözme + otopilot).

Eski kayıtlarda (2026-12-03 öncesi) card_period_us / card_ap_us / t_tick /
n_skip yok; o kayıtlardan yalnız rtt ve compute çıkar.

Kullanım:
  python analysis/zamanlama.py                      # en son HIL kaydı
  python analysis/zamanlama.py data/hil/a.csv data/hil/b.csv --ad kampanya
Çıktı: data/zamanlama/<ad>.png + <ad>.md (özet), ekrana da özet.
"""
import argparse
import glob
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
PERIOD_US = 10_000.0
INJ_NONE = 0
LINK_OK = 1


def load(path):
    with open(path, encoding="utf-8") as f:
        header = f.readline().strip()
        cols = f.readline().strip().split(",")
    a = np.genfromtxt(path, delimiter=",", skip_header=2)
    if a.ndim == 1:
        a = a[None, :]
    c = {k: a[:, i] for i, k in enumerate(cols)}
    meta = dict(t.split("=", 1) for t in header.lstrip("# ").split() if "=" in t and not t.startswith("olaylar"))
    return c, meta


def stats(x):
    x = np.asarray(x, dtype=float)
    if len(x) == 0:
        return None
    return {"n": len(x), "ort": x.mean(), "std": x.std(), "min": x.min(),
            "p1": np.percentile(x, 1), "med": np.median(x), "p99": np.percentile(x, 99),
            "p999": np.percentile(x, 99.9), "max": x.max()}


def analyse(paths):
    """Kayıtları birleştirir; her ölçü yalnız kendi kaydının içinde hesaplanır
    (iki kaydın arası periyot sayılmaz)."""
    out = {k: [] for k in ("lat_us", "br_per_us", "rtt_ms", "card_per_us", "ap_us", "comp_us")}
    cnt = {"tik": 0, "atlanan_tik": 0, "atlama_olayi": 0, "zaman_asimi": 0, "fg_donma_tik": 0,
           "kopuk_tik": 0, "bilerek_dusen": 0, "sure_s": 0.0, "kayit": 0, "yeni_sutun": 0}
    worst = []      # (değer, kayıt, tik) — en kötü otopilot adımları
    for p in paths:
        c, meta = load(p)
        stale = int(meta.get("fg_donma_tik", 0))
        cnt.setdefault("oncelik", []).append(meta.get("oncelik", "?"))
        n = len(c["tick"])
        cnt["kayit"] += 1
        cnt["tik"] += n
        cnt["fg_donma_tik"] += stale
        cnt["sure_s"] += n / 100.0
        tick = c["tick"].astype(int)
        ok = c["card_ok"] == 1
        inj = c["inj"] if "inj" in c else np.zeros(n)
        link = c["link"] if "link" in c else np.full(n, LINK_OK)
        cnt["bilerek_dusen"] += int((inj != INJ_NONE).sum())
        cnt["kopuk_tik"] += int((link != LINK_OK).sum())
        # Zaman aşımı: paket gerçekten yollandı, bağlantı açık, cevap tik içinde gelmedi.
        cnt["zaman_asimi"] += int(((c["card_ok"] == 0) & (inj == INJ_NONE) & (link == LINK_OK)).sum())
        out["rtt_ms"].append(c["rtt_ms"][ok])
        out["comp_us"].append(c["card_compute_us"][ok])
        if "t_tick" not in c:
            continue
        cnt["yeni_sutun"] += 1
        sched = (tick + 1) * PERIOD_US / 1e6
        out["lat_us"].append((c["t_tick"] - sched) * 1e6)
        consec = np.diff(tick) == 1
        out["br_per_us"].append(np.diff(c["t_tick"])[consec] * 1e6)
        cnt["atlanan_tik"] += int(c["n_skip"].sum())
        cnt["atlama_olayi"] += int((c["n_skip"] > 0).sum())
        # Kartın periyodu yalnız iki ardışık, cevaplanmış tik arasında anlamlı
        # (atlanan/düşen pakette kart iki tiki tek periyotta görür).
        cp = c["card_period_us"]
        good = ok & (cp > 0)
        good[1:] &= consec & ok[:-1]
        good[0] = False
        out["card_per_us"].append(cp[good])
        apu = c["card_ap_us"]
        m = ok & (apu >= 0)
        # İlk cevaplı tik: kart seq'in geriye gittiğini görüp autopilot_reset()
        # çağırır; uçuş adımı değil, WCET'e girmez (wcet_kampanya.py ile aynı).
        first = np.argmax(ok) if ok.any() else None
        if first is not None:
            cnt.setdefault("sifirlama_us", []).append(apu[first])
            m[first] = False
        out["ap_us"].append(apu[m])
        idx = np.where(m)[0]
        if len(idx):
            j = idx[np.argsort(apu[idx])[-3:]]
            worst += [(apu[i], os.path.basename(p), int(tick[i])) for i in j]
    out = {k: np.concatenate(v) if v else np.array([]) for k, v in out.items()}
    worst.sort(reverse=True)
    return out, cnt, worst[:5]


def fmt(s, unit, nd=1):
    if s is None:
        return "veri yok"
    f = f"{{:.{nd}f}}"
    return (f"medyan {f.format(s['med'])} / p99 {f.format(s['p99'])} / p99,9 {f.format(s['p999'])} / "
            f"max {f.format(s['max'])} {unit} (min {f.format(s['min'])}, std {f.format(s['std'])}, n {s['n']})")


def summary(out, cnt, worst, paths):
    S = {k: stats(v) for k, v in out.items()}
    L = []
    L.append(f"Kayıt: {cnt['kayit']} ({cnt['sure_s']:.0f} s, {cnt['tik']} tik); "
             f"zamanlama sütunlu: {cnt['yeni_sutun']}")
    for p, o in zip(paths, cnt["oncelik"]):
        L.append(f"  - {os.path.relpath(p, ROOT)}  (köprü önceliği: {o})")
    L.append("")
    L.append("Köprü (PC)")
    L.append(f"  tik gecikmesi (çizelgeye göre): {fmt(S['lat_us'], 'µs')}")
    L.append(f"  tik periyodu: {fmt(S['br_per_us'], 'µs')}")
    L.append(f"  kaçırılan deadline (atlanan tik): {cnt['atlanan_tik']} tik, {cnt['atlama_olayi']} olay")
    L.append(f"  FlightGear donmasında bekleme: {cnt['fg_donma_tik']} tik (deadline değil, dünya durdu)")
    L.append("Hat (USB CDC)")
    L.append(f"  gidiş-dönüş: {fmt(S['rtt_ms'], 'ms', 2)}")
    L.append(f"  kaçırılan deadline (zaman aşımı, >10 ms): {cnt['zaman_asimi']} "
             f"(bilerek düşürülen/bozulan paket {cnt['bilerek_dusen']}, kart kopukken {cnt['kopuk_tik']} tik ayrı)")
    L.append("Kart (STM32F411 @ 96 MHz, DWT)")
    L.append(f"  paket periyodu: {fmt(S['card_per_us'], 'µs')}")
    if S["card_per_us"]:
        jit = S["card_per_us"]
        L.append(f"    jitter: std {jit['std']:.1f} µs, p1–p99 aralığı {jit['p99'] - jit['p1']:.1f} µs")
    L.append(f"  otopilot adımı (ap_cyc): {fmt(S['ap_us'], 'µs')}")
    if S["ap_us"]:
        L.append(f"    gözlenen WCET {S['ap_us']['max']:.1f} µs = 10 ms bütçenin %{S['ap_us']['max'] / 100:.2f}'i")
        for v, f, t in worst:
            L.append(f"      {v:.1f} µs  {f} tik {t}")
    if cnt.get("sifirlama_us"):
        L.append(f"    (koşu başı sıfırlama tiki ayrı: {max(cnt['sifirlama_us']):.1f} µs)")
    L.append(f"  çerçeve tamam → cevap hazır (USB + çözme + otopilot): {fmt(S['comp_us'], 'µs')}")
    return "\n".join(L), S


def plot(out, S, title, png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, 2, figsize=(12, 8))
    panels = [
        (ax[0, 0], "card_per_us", "Kartta paket periyodu [µs]", None),
        (ax[0, 1], "ap_us", "Otopilot adımı, kartta [µs]", None),
        (ax[1, 0], "lat_us", "Köprü tik gecikmesi (çizelgeye göre) [µs]", None),
        (ax[1, 1], "rtt_ms", "Gidiş-dönüş (köprü → kart → köprü) [ms]", 10.0),
    ]
    for a, k, lab, deadline in panels:
        x = out[k]
        if len(x) == 0:
            a.text(0.5, 0.5, "veri yok (eski kayıt)", ha="center", va="center", transform=a.transAxes)
            a.set_xlabel(lab)
            continue
        a.hist(x, bins=200, color="#3b6ea8", log=True)
        s = S[k]
        a.axvline(s["max"], color="#c0392b", lw=1, ls="--")
        a.set_title(f"medyan {s['med']:.4g}, p99 {s['p99']:.4g}, max {s['max']:.4g}", fontsize=10)
        if deadline is not None:
            a.axvline(deadline, color="k", lw=1)
            a.text(deadline, a.get_ylim()[1] * 0.5, " deadline", fontsize=8)
        a.set_xlabel(lab)
        a.set_ylabel("tik sayısı (log)")
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(png, dpi=130)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("kayit", nargs="*", help="HIL kayıtları (CSV); verilmezse en son data/hil kaydı")
    ap.add_argument("--ad", help="çıktı adı (varsayılan: tek kayıtta kaydın adı)")
    args = ap.parse_args()
    paths = args.kayit or [max(glob.glob(os.path.join(ROOT, "data", "hil", "hil_seed*.csv")),
                               key=os.path.getmtime)]
    paths = [os.path.abspath(p) for p in paths]
    name = args.ad or os.path.splitext(os.path.basename(paths[0]))[0]
    out, cnt, worst = analyse(paths)
    text, S = summary(out, cnt, worst, paths)
    print(text)
    d = os.path.join(ROOT, "data", "zamanlama")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, name + ".md"), "w", encoding="utf-8") as f:
        f.write(f"# Zamanlama: {name}\n\n```\n{text}\n```\n")
    plot(out, S, f"Zamanlama — {name}", os.path.join(d, name + ".png"))
    print(f"\ncikti: data/zamanlama/{name}.md / .png")


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    main()
