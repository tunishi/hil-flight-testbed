"""
Uçuş kaydından adım cevabı metrikleri (sil_fly.py kayıtları, SIL ya da HIL).

  - devreye giriş anındaki GERÇEK hâl (FlightGear): yön, yatış, pitch, hız, dikey hız
  - +50 m irtifa adımı (gerçek basınç irtifası; rapor_grafikleri.step_metrics):
    yükselme (10–90 %), aşım, ±%5 oturma, son 30 s irtifa ve hız RMS
  - heading adımı: aşım ve ±%5 oturma, hem kestirime hem gerçeğe göre
    (gerçek ile kestirim arasındaki fark manyetometre kalibrasyon artığıdır)
  - devredeyken kumandaların en küçük / en büyük değeri

Kullanım:
  python analysis/adim_metrikleri.py data/sil/sil_seed42_20261118_175240.csv [...]
"""
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)

from analysis.rapor_grafikleri import load, step_metrics, unwrap_near  # noqa: E402


def engage_state(c):
    k = int(np.argmax(c["engaged"] > 0.5))
    vz = c["alt"][k] - c["alt"][max(0, k - 100)]   # 1 s'lik fark (100 Hz)
    return {"hdg": c["heading"][k], "roll": c["roll"][k], "pitch": c["pitch"][k],
            "hiz": c["airspeed"][k], "vz": vz}


def heading_step(c, est):
    t = c["t_wall"]
    th = np.degrees(c["tgt_hdg"])
    js = [k for k in np.flatnonzero(np.abs(np.diff(th)) > 20) if t[k] > 10]
    if not js:
        return None
    i = js[0]
    h0, h1 = th[i], th[i + 1]
    m = (t > t[i]) & (t < t[i] + 50)
    y = np.degrees(c["est_yaw"]) if est else c["heading"]
    y = unwrap_near(y[m], h1)
    s = (y - h0) / (h1 - h0)
    out = np.flatnonzero(np.abs(s - 1) > 0.05)
    return {"asim_yuzde": (s.max() - 1) * 100, "oturma_s": t[m][out[-1]] - t[i] if len(out) else 0.0,
            "son_hata": y[-1] - h1}


def main():
    for path in sys.argv[1:]:
        rel = os.path.relpath(os.path.abspath(path), ROOT).replace("\\", "/")
        c = load(rel)
        print(f"== {rel}")
        e = engage_state(c)
        print(f"  devreye giris (gercek): yon {e['hdg']:.1f}°, yatis {e['roll']:+.1f}°, pitch {e['pitch']:+.1f}°, "
              f"hiz {e['hiz']:.1f} m/s, vz {e['vz']:+.1f} m/s")
        # Devreye girişte hedef 0'dan irtifaya sıçrar; adım ancak 10. s'den sonra sayılır.
        if np.any((np.diff(c["tgt_alt"]) > 40) & (c["t_wall"][:-1] > 10)):
            r = step_metrics(c)
            print(f"  irtifa adimi: yukselme {r['yukselme_s']:.1f} s, asim %{r['asim_yuzde']:.1f} "
                  f"({r['asim_m']:.2f} m), oturma {r['oturma_s']:.1f} s | son 30 s: irtifa RMS "
                  f"{r['irtifa_rms_m']:.2f} m, hiz RMS {r['hiz_rms']:.2f} m/s")
        for est, name in ((True, "kestirim"), (False, "gercek")):
            h = heading_step(c, est)
            if h:
                print(f"  heading adimi ({name}): asim %{h['asim_yuzde']:.1f}, oturma {h['oturma_s']:.1f} s, "
                      f"son hata {h['son_hata']:+.1f}°")
        eng = c["engaged"] > 0.5
        print("  kumanda (devredeyken): " + ", ".join(
            f"{k} {c[k][eng].min():+.2f}..{c[k][eng].max():+.2f}" for k in ("ail", "ele", "thr")))


if __name__ == "__main__":
    main()
