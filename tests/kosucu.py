"""
Senaryo koşucusu: senaryoları sırayla uçurur, her kaydı kabul kriterlerine göre
ölçer, GEÇTİ/KALDI tablosu yazar.

Test kampanyası arayüzden tıklanarak değil buradan koşulur. Her senaryo bir
sil_fly.py uçuşudur (--senaryo, --fg-reset, --hazirlikta-duzle: sabit başlangıç).
FlightGear doğru uçakla açık olmalı (flightgear/start_hil_havada.bat --ucak X);
HIL'de kart takılı ve aynı uçakla derlenmiş olmalı.

Kullanım:
  python tests/kosucu.py --ucak rascal110                      # tüm senaryolar, SIL
  python tests/kosucu.py --ucak rascal110 --hil irtifa_adim gps_kaybi
  python tests/kosucu.py --degerlendir data/sil/sil_seed42_....csv [...]   # uçmadan

Çıktı: data/kampanya/<zaman>_<uçak>_<sil|hil>/
  sonuc.md, sonuc.csv     senaryo × kriter → değer, eşik, GEÇTİ/KALDI
  senaryolar/             o an kullanılan senaryo dosyalarının kopyası (eşikler)
Çıkış kodu: hepsi geçtiyse 0.
"""
import argparse
import csv
import glob
import math
import os
import re
import shutil
import subprocess
import sys
from datetime import datetime

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)

import yaml  # noqa: E402

from bridge import scenario as scn  # noqa: E402
from tests import kriterler  # noqa: E402

SCN_DIR = os.path.join(ROOT, "tests", "senaryolar")
SIL_FLY = os.path.join(ROOT, "bridge", "tools", "sil_fly.py")


def scenario_path(name_or_path):
    if os.path.exists(name_or_path):
        return os.path.abspath(name_or_path)
    p = os.path.join(SCN_DIR, f"{name_or_path}.yaml")
    if not os.path.exists(p):
        raise SystemExit(f"senaryo bulunamadi: {name_or_path}")
    return p


def fly(path, ucak, hil, mavlink=False, kontrol="pid"):
    """sil_fly.py ile uçar, çıktısını ekrana aktarır, kayıt CSV'sinin yolunu döndürür."""
    cmd = [sys.executable, "-u", SIL_FLY, "--ucak", ucak, "--senaryo", path,
           "--fg-reset", "--hazirlikta-duzle", "--kontrol", kontrol] + ([] if mavlink else ["--mavlink-yok"]) + (["--hil"] if hil else [])
    csv_path = None
    # Alt süreç UTF-8 yazsın (yoksa Windows konsol kod sayfası, ° ve Türkçe harfler bozulur).
    env = dict(os.environ, PYTHONIOENCODING="utf-8")
    with subprocess.Popen(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env,
                          text=True, encoding="utf-8", errors="replace") as p:
        for line in p.stdout:
            print("   | " + line.rstrip())
            m = re.match(r"kayit: (.+)\.csv", line.strip())
            if m:
                csv_path = os.path.join(ROOT, m.group(1) + ".csv")
    if p.returncode != 0 or csv_path is None:
        raise RuntimeError(f"ucus basarisiz (cikis {p.returncode})")
    return csv_path


def header_of(csv_path):
    with open(csv_path, encoding="utf-8") as f:
        h = f.readline()
    return dict(kv.split("=", 1) for kv in h[1:].split() if "=" in kv)


def fmt(v):
    if math.isinf(v):
        return "olmadı"
    return f"{v:.2f}" if abs(v) < 100 else f"{v:.0f}"


def main():
    # Konsol/günlük kod sayfası yazamadığı karakterde koşu çökmesin (2026-11-18 ilk kampanya böyle düştü).
    sys.stdout.reconfigure(errors="replace")
    ap = argparse.ArgumentParser()
    ap.add_argument("senaryolar", nargs="*", help="senaryo adlari ya da dosyalari (vars. tests/senaryolar/*.yaml)")
    ap.add_argument("--ucak", default="rascal110")
    ap.add_argument("--hil", action="store_true", help="otopilot kartta")
    ap.add_argument("--mavlink", action="store_true", help="QGroundControl'e yayinla (yer istasyonundan tek senaryo)")
    ap.add_argument("--kontrol", choices=["pid", "ag"], default="pid",
                    help="seyir kontrolcusu: kaskad PID ya da sinir agi (ayni kriterler)")
    ap.add_argument("--degerlendir", nargs="+", metavar="CSV",
                    help="ucmadan: var olan kayitlari basliktaki senaryoya gore degerlendir")
    args = ap.parse_args()

    runs = []   # (senaryo yolu, csv yolu)
    if args.degerlendir:
        for c in args.degerlendir:
            h = header_of(c)
            if "senaryo" not in h or h["senaryo"] == "komut_satiri":
                raise SystemExit(f"{c}: baslikta senaryo yok (--senaryo ile ucurulmamis)")
            runs.append((scenario_path(h["senaryo"]), os.path.abspath(c)))
        h0 = header_of(args.degerlendir[0])
        ucak, mode, kontrol = h0.get("ucak", "?"), h0.get("mod", "?"), h0.get("kontrol", "pid")
    else:
        names = args.senaryolar or sorted(glob.glob(os.path.join(SCN_DIR, "*.yaml")))
        paths = [scenario_path(n) for n in names]
        ucak, mode, kontrol = args.ucak, "hil" if args.hil else "sil", args.kontrol
        for i, p in enumerate(paths, 1):
            sc = scn.load(p)
            print(f"\n=== [{i}/{len(paths)}] {sc.name}: {sc.description} ({sc.duration:.0f} s)")
            try:
                runs.append((p, fly(p, ucak, args.hil, args.mavlink, kontrol)))
            except RuntimeError as e:
                print(f"!!! {sc.name}: {e}")
                runs.append((p, None))

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out = os.path.join(ROOT, "data", "kampanya", f"{stamp}_{ucak}_{mode}" + ("_ag" if kontrol == "ag" else ""))
    os.makedirs(os.path.join(out, "senaryolar"), exist_ok=True)
    table = []   # (senaryo, kayıt, kriter, değer, eşik, sonuç)
    for p, c in runs:
        sc = scn.load(p)
        shutil.copy(p, os.path.join(out, "senaryolar", os.path.basename(p)))
        with open(p, encoding="utf-8") as f:
            ver = yaml.safe_load(f).get("criteria_version", "?")
        if c is None:
            table.append((sc.name, "-", "uçuş tamamlanmadı", math.nan, "", "KALDI"))
            continue
        rec = os.path.relpath(c, ROOT).replace("\\", "/")
        data = kriterler.load(c)
        for desc, v, lim, ok in kriterler.evaluate(data, sc):
            table.append((f"{sc.name} (v{ver})", rec, desc, v, lim, "GEÇTİ" if ok else "KALDI"))

    n_ok = sum(r[5] == "GEÇTİ" for r in table)
    with open(os.path.join(out, "sonuc.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["senaryo", "kayit", "kriter", "deger", "esik", "sonuc"])
        w.writerows(table)
    lines = [f"# Kampanya {stamp} — {ucak}, {mode.upper()}" + (", sinir ağı" if kontrol == "ag" else ""), "",
             f"**{n_ok} / {len(table)} kriter geçti.** Eşikler `senaryolar/` kopyasında (koşudan önce yazıldı).", "",
             "| Senaryo | Kriter | Ölçülen | Eşik | Sonuç |", "|---|---|---|---|---|"]
    lines += [f"| {s} | {d} | {fmt(v) if v == v else '-'} | {lim} | {'✅' if r == 'GEÇTİ' else '❌'} {r} |"
              for s, _, d, v, lim, r in table]
    lines += ["", "Kayıtlar:", ""] + sorted({f"- `{rec}`" for _, rec, *_ in table if rec != "-"})
    with open(os.path.join(out, "sonuc.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    print(f"\n{'Senaryo':24s} {'Kriter':52s} {'Olculen':>9s} {'Esik':>8s}  Sonuc")
    for s, _, d, v, lim, r in table:
        print(f"{s:24s} {d:52s} {fmt(v) if v == v else '-':>9s} {lim:>8s}  {r}")
    print(f"\n{n_ok} / {len(table)} kriter gecti.  Sonuc: {os.path.relpath(out, ROOT)}")
    sys.exit(0 if n_ok == len(table) else 1)


if __name__ == "__main__":
    main()
