"""
SIL/HIL uçuş kaydını (data/sil|hil/*.csv) MATLAB'ın okuyacağı .mat dosyasına çevirir.

    python analysis/matlab_aktar.py data/sil/sil_seed42_<zaman>.csv  [-o cikti.mat]

Çıktı kaydın yanına aynı adla .mat. MATLAB'da:

    d = load('sil_seed42_<zaman>.mat');
    plot(d.t, d.u_ele, d.t, d.q)

Birimler SI: açılar rad, açısal hız rad/s, ivme m/s^2 (gövde ekseni, özgül
ivme), irtifa m (gerçek basınç irtifası), hız m/s. Kumandalar FG işaretleriyle
(-1..1, gaz 0..1; elevator + = burun aşağı, aileron + = sağa yatış).

Değişkenler:
  t, Ts            zaman [s] (köprü tik ızgarası, 0,01 s adım) ve örnekleme süresi
  u_ail u_ele u_rud u_thr   FG'ye giden kumanda (otopilot + tanılama sinyali)
  exc_ail ...      yalnız tanılama sinyali (olay yoksa 0); kapalı döngüde
                   enstrüman değişkeni olarak kullanılabilir
  p q r            gerçek açısal hız (FG)
  phi theta psi    gerçek Euler açıları
  ax ay az         gerçek özgül ivme
  V h              gerçek hava hızı ve basınç irtifası
  est_*            kartın/DLL'in kestirimi (karşılaştırma için)
  engaged          otopilot modu
  seg              tanılama olayları: tablo yerine struct dizisi
                   (axis, shape, value, t0, t1, i0, i1; i MATLAB indeksi, 1'den)
  header           kaydın ilk satırı (seed, uçak, senaryo ...)
"""
import argparse
import json
import os
import sys

import numpy as np
from scipy.io import savemat

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load(path):
    with open(path, encoding="utf-8") as f:
        lines = f.read().splitlines()
    header = lines[0] if lines and lines[0].startswith("#") else ""
    body = [x for x in lines if not x.startswith("#")]
    cols = body[0].split(",")
    a = np.genfromtxt(body[1:], delimiter=",")
    return header, {k: a[:, i] for i, k in enumerate(cols)}


def events_from_header(header):
    if "olaylar=" not in header:
        return []
    s = header.split("olaylar=", 1)[1]
    # JSON dizisi; arkasından başka alanlar gelir, ilk tam diziyi çöz.
    ev, _ = json.JSONDecoder().raw_decode(s)
    return ev


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("csv")
    ap.add_argument("-o", "--out")
    args = ap.parse_args()

    header, c = load(args.csv)
    if "exc_ele" not in c:
        print("UYARI: kayitta exc_* sutunu yok (tanilama destegi oncesi kayit); exc_* sifir yazilacak.")
        for k in ("exc_ail", "exc_ele", "exc_rud", "exc_thr"):
            c[k] = np.zeros_like(c["tick"])

    # Zaman: tik ızgarası (tick * 0,01). t_wall duvar saati, atlanan tikte boşluk bırakır.
    Ts = 0.01
    t = c["tick"] * Ts
    alt = (1.0 - (c["baro_true_pa"] / 101325.0) ** 0.190263) / 2.25577e-5
    d = {
        "t": t, "Ts": Ts, "header": header,
        "u_ail": c["ail"], "u_ele": c["ele"], "u_rud": c["rud"], "u_thr": c["thr"],
        "exc_ail": c["exc_ail"], "exc_ele": c["exc_ele"], "exc_rud": c["exc_rud"], "exc_thr": c["exc_thr"],
        "p": c["p_true"], "q": c["q_true"], "r": c["r_true"],
        "phi": np.radians(c["roll"]), "theta": np.radians(c["pitch"]), "psi": np.radians(c["heading"]),
        "ax": c["ax_true"], "ay": c["ay_true"], "az": c["az_true"],
        "V": c["airspeed"], "h": alt,
        "est_phi": c["est_roll"], "est_theta": c["est_pitch"], "est_psi": c["est_yaw"],
        "est_h": c["est_alt"], "est_V": c["est_airspeed"],
        "engaged": c["engaged"], "roll_cmd": c["roll_cmd"], "pitch_cmd": c["pitch_cmd"],
    }

    seg = []
    for ev in events_from_header(header):
        if ev.get("type") != "excitation":
            continue
        t0, t1 = ev["t"], ev["t"] + ev["duration"]
        idx = np.flatnonzero((t >= t0) & (t < t1))
        if idx.size == 0:
            continue
        seg.append({"axis": ev["axis"], "shape": str(ev["shape"]), "value": ev["value"],
                    "t0": t0, "t1": t1, "i0": int(idx[0]) + 1, "i1": int(idx[-1]) + 1})
    if seg:
        d["seg"] = np.array(seg, dtype=object)

    # Kopuk/kayıp tiklerde NaN olabilir; MATLAB'da isnan ile ayıklanır.
    nan = {k: int(np.isnan(v).sum()) for k, v in d.items() if isinstance(v, np.ndarray) and v.dtype.kind == "f"}
    nan = {k: n for k, n in nan.items() if n}

    out = args.out or os.path.splitext(args.csv)[0] + ".mat"
    savemat(out, d, do_compression=True, oned_as="column")
    print(f"{out}: {len(t)} ornek, {t[-1]:.1f} s, {len(seg)} tanilama bolumu")
    for s in seg:
        print(f"  {s['axis']:9s} {s['shape']:7s} A={s['value']:g}  {s['t0']:g}-{s['t1']:g} s")
    if nan:
        print("  NaN iceren degiskenler:", ", ".join(f"{k} ({n})" for k, n in nan.items()))


if __name__ == "__main__":
    sys.exit(main())
