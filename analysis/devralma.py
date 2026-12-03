"""
Devralma sıçraması (güz hedefi 5, sarsıntısız devralma): otopilotun devreye
girdiği her anda FlightGear'a giden kumandanın ne kadar sıçradığı.

Devreye giriş anları kayıttan bulunur:
  - ilk devreye alma: `engaged` 0 → 1
  - kart kaybından sonra: `link` ALIGN (2) → OK (1)
Her an için ±0,5 s penceresinde tikten tike en büyük kumanda değişimi
(|u[k] − u[k−1]|) ve o tikteki önce/sonra değerleri verilir. Normal uçuşta
tikten tike değişim ~0,01 mertebesindedir; devralmadaki sıçrama bunun çok üstüne
çıkar.

Kullanım:
  python analysis/devralma.py data/sil/a.csv [data/sil/b.csv ...]
"""
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
CTL = ("ail", "ele", "rud", "thr")
LINK_OK, LINK_ALIGN = 1, 2
WIN = 50   # tik, ±0,5 s


def load(path):
    with open(path, encoding="utf-8") as f:
        f.readline()
        cols = f.readline().strip().split(",")
    a = np.genfromtxt(path, delimiter=",", skip_header=2)
    return {k: a[:, i] for i, k in enumerate(cols)}


def edges(c):
    out = []
    eng = c["engaged"]
    k = int(np.argmax(eng > 0.5))
    if eng[k] > 0.5:
        out.append(("ilk devreye alma", k))
    link = c["link"]
    for k in np.flatnonzero((link[1:] == LINK_OK) & (link[:-1] == LINK_ALIGN)) + 1:
        out.append(("kart kaybından sonra", int(k)))
    return out


def jumps(c, k):
    rows = []
    for n in CTL:
        u = c[n]
        lo, hi = max(1, k - WIN), min(len(u), k + WIN)
        d = np.abs(np.diff(u[lo - 1:hi]))
        j = lo + int(np.argmax(d))
        rows.append((n, float(d.max()), float(u[j - 1]), float(u[j]), (j - k) / 100.0))
    return rows


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    for p in sys.argv[1:]:
        c = load(p)
        print(f"\n{os.path.relpath(p, ROOT)}")
        for name, k in edges(c):
            print(f"  {name}, t = {c['tick'][k] / 100:.2f} s")
            for n, d, a, b, dt in jumps(c, k):
                print(f"    {n}: en büyük tik-tik sıçrama {d:.3f} ({a:+.3f} → {b:+.3f}, {dt:+.2f} s)")
        # karşılaştırma için: devreden uzak normal uçuşta tik-tik değişimin p99'u
        m = c["engaged"] > 0.5
        for _, k in edges(c):
            m[max(0, k - 200):k + 200] = False
        if m.sum() > 2:
            q = {n: np.percentile(np.abs(np.diff(c[n][m])), 99) for n in CTL}
            print("  normal uçuşta tik-tik değişim p99: " + ", ".join(f"{n} {v:.4f}" for n, v in q.items()))


if __name__ == "__main__":
    main()
