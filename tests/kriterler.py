"""
Kabul kriterleri: bir uçuş kaydını (sil_fly.py CSV) senaryonun kriterlerine göre ölçer.

Kriter biçimi (senaryo dosyasında):

    criteria:
      - {metric: asim_yuzde, signal: irtifa, event: 0, max: 10}
      - {metric: takip_rms, signal: irtifa, window: [100, 160], max: 2.0}

Sinyaller: irtifa [m], heading [°], hiz [m/s], roll [°], pitch [°].
  gerçek  : FlightGear'ın durumu (irtifa = gerçek statik basınçtan basınç irtifası)
  kestirim: otopilotun kestirimi (kayıttaki est_*)
  hedef   : otopilota verilen hedef (yalnız irtifa, heading, hız)

Metrikler (zamanlar kayıt başından saniye; window verilmezse devreye girişten sona):
  takip_rms / takip_maks     gerçek − hedef (source: kestirim ile kestirim − hedef)
  kestirim_rms / kestirim_maks   kestirim − gerçek
  mutlak_maks                en büyük |gerçek| (ör. yatış: arızada uçak ne kadar yattı)
  yon_degisimi               yalnız roll: pencerede dış halkanın roll komutunun kaç kez yön
                             değiştirdiği (|komut| > `esik` derece, vars. 5, olan tikler
                             arasında). 180° dönüşte yön kararsızlığını sayar (2026-12-03)
  yukselme_s, asim_yuzde, oturma_s   event. olayın adım cevabı (gerçek; source: kestirim);
                             asim_yuzde: yanıt adımın %90'ına varmadıysa ∞ (sürüm 2);
                             adım büyüklüğü hedefteki sıçramadan; pencere: olaydan sonraki
                             olaya ya da `span` saniyeye kadar (varsayılan 60)
  toparlanma_s               event. olaydan sonra kestirim hatasının en büyük olduğu andan
                             itibaren |kestirim − gerçek| < `esik` en az `tut` s (vars. 5)
                             kesintisiz sağlanana kadar geçen süre, olay anından ölçülür
Eşik: max ya da min. Açılar için farklar ±180°'ye sarılır.
Kartın cevap vermediği tiklerde (paket kaybı, bozuk CRC, zaman aşımı) kestirim
kayıtta NaN'dır; metrikler bu tikleri atlar, toparlanma süresini kesmez.
"""
import math
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)

from analysis.rapor_grafikleri import load as load_csv  # noqa: E402

ANGLES = ("heading", "roll", "pitch")
UNITS = {"irtifa": "m", "heading": "°", "hiz": "m/s", "roll": "°", "pitch": "°"}


def load(path):
    rel = os.path.relpath(os.path.abspath(path), ROOT).replace("\\", "/")
    c = load_csv(rel)
    c["t"] = c["t_wall"]
    return c


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


def series(c, signal, kind):
    if signal == "irtifa":
        return {"gercek": c["alt"], "kestirim": c["est_alt"], "hedef": c["tgt_alt"]}[kind]
    if signal == "hiz":
        return {"gercek": c["airspeed"], "kestirim": c["est_airspeed"], "hedef": c["tgt_spd"]}[kind]
    if signal == "heading":
        return {"gercek": c["heading"], "kestirim": np.degrees(c["est_yaw"]),
                "hedef": np.degrees(c["tgt_hdg"])}[kind]
    if signal in ("roll", "pitch"):
        if kind == "komut":
            return np.degrees(c[f"{signal}_cmd"])
        if kind == "hedef":
            raise ValueError(f"{signal} icin hedef yok")
        return {"gercek": c[signal], "kestirim": np.degrees(c[f"est_{signal}"])}[kind]
    raise ValueError(f"bilinmeyen sinyal: {signal}")


def diff(c, signal, a, b):
    d = series(c, signal, a) - series(c, signal, b)
    return wrap(d) if signal in ANGLES else d


def engage_t(c):
    return c["t"][int(np.argmax(c["engaged"] > 0.5))]


def window_mask(c, crit):
    w = crit.get("window")
    a, b = (w[0], w[1]) if w else (engage_t(c), c["t"][-1] + 1)
    return (c["t"] >= a) & (c["t"] <= b) & (c["engaged"] > 0.5)


def step_index(c, signal, ev_t):
    """Olaydan sonra hedefin ilk değiştiği tik (adım anı)."""
    tg = series(c, signal, "hedef")
    d = np.abs(wrap(np.diff(tg)) if signal in ANGLES else np.diff(tg))
    ks = [k for k in np.flatnonzero(d > 1e-6) if c["t"][k] >= ev_t - 0.5]
    if not ks:
        raise ValueError(f"{ev_t} s'den sonra {signal} hedefinde adim yok")
    return ks[0] + 1


def step_response(c, crit, events):
    signal = crit["signal"]
    ev = events[crit["event"]]
    k = step_index(c, signal, ev["t"])
    t = c["t"]
    later = [e["t"] for e in events if e["t"] > ev["t"] + 0.5]
    t_end = min([t[k] + crit.get("span", 60.0)] + later)
    m = (t >= t[k]) & (t < t_end)
    y = series(c, signal, crit.get("source", "gercek"))
    tg = series(c, signal, "hedef")
    y0, y1 = tg[k - 1], tg[k]
    step = wrap(y1 - y0) if signal in ANGLES else y1 - y0
    rel = (wrap(y[m] - y0) if signal in ANGLES else y[m] - y0) / step
    tm = t[m]
    metric = crit["metric"]
    if metric == "asim_yuzde":
        # criteria_version 2: yanıt adımın %90'ına hiç varmadıysa aşım tanımsız
        # (ters yöne gitti ya da oturmadı) → ∞, KALDI. Sürüm 1'de ham değer
        # dönüyordu; ters yöndeki uçuş negatif çıkıp "≤ eşik"ten GEÇTİ alıyordu.
        # Hedefi geçmeyen yanıtın aşımı 0.
        if not np.nanmax(rel) >= 0.9:
            return math.inf
        return max(0.0, (np.nanmax(rel) - 1.0) * 100.0)
    if metric == "yukselme_s":
        if np.nanmax(rel) < 0.9:
            return math.inf
        return tm[np.argmax(rel >= 0.9)] - tm[np.argmax(rel >= 0.1)]
    out = np.flatnonzero(np.abs(rel - 1.0) > 0.05)
    if len(out) and out[-1] == len(rel) - 1:
        return math.inf          # pencere sonunda hâlâ bandın dışında: oturmadı
    return tm[out[-1]] - t[k] if len(out) else 0.0


def recovery(c, crit, events):
    signal = crit["signal"]
    ev_t = events[crit["event"]]["t"]
    tol, hold = crit["esik"], crit.get("tut", 5.0)
    t = c["t"]
    err = np.abs(diff(c, signal, "kestirim", "gercek"))
    m = t >= ev_t
    k_peak = np.flatnonzero(m)[np.nanargmax(err[m])]
    ok = (err < tol) | np.isnan(err)     # kestirimsiz tik bekleyişi bozmaz
    start = None
    for k in range(k_peak, len(t)):
        if ok[k]:
            start = t[k] if start is None else start
            if t[k] - start >= hold:
                return start - ev_t
        else:
            start = None
    return math.inf


def evaluate_one(c, crit, events):
    metric = crit["metric"]
    signal = crit["signal"]
    if metric in ("takip_rms", "takip_maks", "kestirim_rms", "kestirim_maks", "mutlak_maks"):
        m = window_mask(c, crit)
        if metric.startswith("takip"):
            d = diff(c, signal, crit.get("source", "gercek"), "hedef")[m]
        elif metric == "mutlak_maks":
            d = series(c, signal, "gercek")[m]
        else:
            d = diff(c, signal, "kestirim", "gercek")[m]
        d = d[np.isfinite(d)]
        if not len(d):
            return math.nan
        return float(np.sqrt(np.mean(d ** 2))) if metric.endswith("rms") else float(np.abs(d).max())
    if metric in ("asim_yuzde", "yukselme_s", "oturma_s"):
        return float(step_response(c, crit, events))
    if metric == "yon_degisimi":
        x = series(c, signal, "komut")[window_mask(c, crit)]
        x = x[np.isfinite(x) & (np.abs(x) > crit.get("esik", 5.0))]
        return float(np.count_nonzero(np.diff(np.sign(x))))
    if metric == "toparlanma_s":
        return float(recovery(c, crit, events))
    raise ValueError(f"bilinmeyen metrik: {metric}")


def describe(crit):
    parts = [crit["metric"], crit["signal"]]
    if crit.get("source") and crit["metric"] != "toparlanma_s":
        parts.append(f"({crit['source']})")
    if "event" in crit:
        parts.append(f"olay {crit['event']}")
    if crit.get("window"):
        parts.append(f"[{crit['window'][0]:g}–{crit['window'][1]:g} s]")
    if "esik" in crit and crit["metric"] != "yon_degisimi":
        parts.append(f"< {crit['esik']:g} {UNITS[crit['signal']]}")
    return " ".join(parts)


def evaluate(c, scenario):
    """[(kriter açıklaması, değer, eşik metni, geçti mi)]"""
    events = [{"t": e.t, "type": e.type} for e in scenario.events]
    rows = []
    for crit in scenario.criteria:
        v = evaluate_one(c, crit, events)
        if "max" in crit:
            ok, lim = v <= crit["max"], f"<= {crit['max']:g}"
        else:
            ok, lim = v >= crit["min"], f">= {crit['min']:g}"
        rows.append((describe(crit), v, lim, bool(ok)))
    return rows
