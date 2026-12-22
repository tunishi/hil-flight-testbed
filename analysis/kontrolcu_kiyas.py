"""
İki kampanyanın (aynı senaryolar, aynı kriterler) sonuçlarını yan yana koyar:
ör. kaskad PID ile sinir ağı kontrolcüsü.

Kriterler kampanyaların sonuc.csv dosyalarından okunur; uçuş yapılmaz.

Kullanım:
  python analysis/kontrolcu_kiyas.py data/kampanya/<pid> data/kampanya/<ag> [--cikti kiyas.md]
"""
import argparse
import csv
import os


def load(d):
    with open(os.path.join(d, "sonuc.csv"), encoding="utf-8") as f:
        return [(r["senaryo"], r["kriter"], r["deger"], r["esik"], r["sonuc"]) for r in csv.DictReader(f)]


def fmt(v):
    try:
        x = float(v)
    except ValueError:
        return v
    if x != x:
        return "-"
    if x in (float("inf"), float("-inf")):
        return "olmadı"
    return f"{x:.2f}" if abs(x) < 100 else f"{x:.0f}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("a", help="birinci kampanya klasörü (ör. PID)")
    ap.add_argument("b", help="ikinci kampanya klasörü (ör. sinir ağı)")
    ap.add_argument("--ad", nargs=2, default=["PID", "Sinir ağı"])
    ap.add_argument("--cikti")
    args = ap.parse_args()

    ra, rb = load(args.a), load(args.b)
    ib = {(s, k): (v, e, r) for s, k, v, e, r in rb}
    na, nb = args.ad
    ok = lambda r: "✅" if r == "GEÇTİ" else "❌"
    lines = [f"| Senaryo | Kriter | Eşik | {na} | {nb} |", "|---|---|---|---|---|"]
    ca = cb = n = 0
    for s, k, v, e, r in ra:
        if (s, k) not in ib:
            continue
        v2, _, r2 = ib[(s, k)]
        n += 1
        ca += r == "GEÇTİ"
        cb += r2 == "GEÇTİ"
        lines.append(f"| {s} | {k} | {e} | {fmt(v)} {ok(r)} | {fmt(v2)} {ok(r2)} |")
    head = [f"**{na}: {ca} / {n}, {nb}: {cb} / {n} kriter geçti** "
            f"(`{os.path.basename(os.path.normpath(args.a))}` ve `{os.path.basename(os.path.normpath(args.b))}`).", ""]
    txt = "\n".join(head + lines) + "\n"
    print(txt)
    if args.cikti:
        with open(args.cikti, "w", encoding="utf-8") as f:
            f.write(txt)


if __name__ == "__main__":
    main()
