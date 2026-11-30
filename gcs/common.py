"""
Yer istasyonunun ortak parçaları: veri biçimi ve uçuş grafik paneli.

Canlı sekme (UDP 5600 yayını) ve kayıt sekmesi (sil_fly.py CSV'si) aynı
sözlüğü üretir, aynı paneli çizer. Böylece canlıda görülen ile kayıttan
oynatılan aynı eğrilerdir.

Sözlük anahtarları (numpy dizileri, açılar derece):
  t                   kayıt başından s (tik zamanı; senaryo olaylarıyla aynı saat)
  alt est_alt tgt_alt         irtifa [m] (gerçek = gerçek statik basınçtan basınç irtifası)
  hdg est_hdg tgt_hdg         heading (gerçek 360'ta sıçramasın diye açılmış)
  roll est_roll roll_cmd      yatış
  pitch est_pitch             yunuslama
  ias est_ias tgt_spd         hava hızı [m/s]
  ail ele thr                 kumanda
  link engaged fault          durum (link: 0 kopuk, 1 tamam, 2 hizalama)
"""
import math
import os
import sys

import numpy as np
import pyqtgraph as pg
from PyQt6 import QtCore, QtGui, QtWidgets

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

TELEM_PORT = 5600                    # köprü yayınlar (sil_fly.py), biz dinleriz
CMD_ADDR = ("127.0.0.1", 5602)       # köprü dinler (sil_fly.py CMD_ADDR)
PERIOD_S = 0.01
LINK_DOWN, LINK_OK, LINK_ALIGN = 0, 1, 2

TRUE_C, EST_C, CMD_C, TGT_C = "#2a78d6", "#eb6834", "#1baf7a", "#6b6b66"
DOWN_BAND, ALIGN_BAND, FAULT_BAND = (214, 40, 40, 55), (237, 161, 0, 65), (130, 80, 200, 40)
EVENT_C = "#7a3fb8"


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


def near(deg, ref):
    """Açıyı ref'e en yakın tura getirir (NaN geçer)."""
    return ref + wrap(deg - ref)


def unwrap_deg(deg):
    a = np.asarray(deg, dtype=float)
    ok = np.isfinite(a)
    out = a.copy()
    if ok.any():
        out[ok] = np.degrees(np.unwrap(np.radians(a[ok])))
    return out


def fault_text(mask):
    from bridge.scenario import fault_names
    return ", ".join(fault_names(mask)) or "yok"


def finish(d):
    """Ortak son işlemler: heading'leri aynı tura getir, devre dışıyken hedefleri gizle."""
    d["hdg"] = unwrap_deg(d["hdg"])
    d["est_hdg"] = near(d["est_hdg"], d["hdg"])
    d["tgt_hdg"] = near(d["tgt_hdg"], d["hdg"])
    off = d["engaged"] < 0.5
    for k in ("tgt_alt", "tgt_hdg", "tgt_spd"):
        d[k] = np.where(off, np.nan, d[k])
    d["err_roll"] = wrap(d["est_roll"] - d["roll"])
    d["err_pitch"] = wrap(d["est_pitch"] - d["pitch"])
    return d


def from_csv(c):
    """tests/kriterler.load çıktısı → panel sözlüğü."""
    deg = np.degrees
    d = {
        "t": c["tick"] * PERIOD_S,
        "alt": c["alt"], "est_alt": c["est_alt"], "tgt_alt": c["tgt_alt"],
        "hdg": c["heading"], "est_hdg": deg(c["est_yaw"]), "tgt_hdg": deg(c["tgt_hdg"]),
        "roll": c["roll"], "est_roll": deg(c["est_roll"]), "roll_cmd": deg(c["roll_cmd"]),
        "pitch": c["pitch"], "est_pitch": deg(c["est_pitch"]),
        "ias": c["airspeed"], "est_ias": c["est_airspeed"], "tgt_spd": c["tgt_spd"],
        "ail": c["ail"], "ele": c["ele"], "thr": c["thr"],
        "link": c["link"], "engaged": c["engaged"], "fault": c["fault"],
    }
    return finish(d)


def segments(t, mask):
    """mask'in doğru olduğu aralıklar [(t0, t1)]."""
    if len(t) == 0:
        return []
    m = np.asarray(mask, dtype=bool)
    edges = np.flatnonzero(np.diff(m.astype(int)))
    starts = list(edges[~m[edges]] + 1) if len(edges) else []
    ends = list(edges[m[edges]]) if len(edges) else []
    if m[0]:
        starts.insert(0, 0)
    if m[-1]:
        ends.append(len(m) - 1)
    return [(float(t[a]), float(t[b])) for a, b in zip(starts, ends)]


class FlightPlots(pg.GraphicsLayoutWidget):
    """Altı panel: irtifa, heading, yatış, hız, kumanda, kestirim hatası."""

    PANELS = [
        ("İrtifa", "m", [("tgt_alt", "hedef", "tgt"), ("alt", "gerçek (FlightGear)", TRUE_C),
                         ("est_alt", "kestirim", EST_C)]),
        ("Heading", "°", [("tgt_hdg", "hedef", "tgt"), ("hdg", "gerçek", TRUE_C), ("est_hdg", "kestirim", EST_C)]),
        ("Yatış (roll)", "°", [("roll_cmd", "komut", CMD_C), ("roll", "gerçek", TRUE_C),
                               ("est_roll", "kestirim", EST_C)]),
        ("Hava hızı", "m/s", [("tgt_spd", "hedef", "tgt"), ("ias", "gerçek", TRUE_C), ("est_ias", "kestirim", EST_C)]),
        ("Kumanda", "−1…1 / 0…1", [("ail", "aileron", TRUE_C), ("ele", "elevator", EST_C), ("thr", "gaz", CMD_C)]),
        ("Kestirim hatası", "°", [("err_roll", "roll", TRUE_C), ("err_pitch", "pitch", EST_C)]),
    ]

    def __init__(self, interactive=True, panels=None, parent=None):
        """panels: gösterilecek panel başlıkları (None = hepsi)."""
        super().__init__(parent)
        self.setBackground("w")
        self.plots, self.curves = [], {}
        self._bands, self._events = [], []
        self.cursor_lines = []
        self.on_cursor = None
        chosen = [pn for pn in self.PANELS if panels is None or pn[0] in panels]
        for i, (title, unit, curves) in enumerate(chosen):
            p = self.addPlot(row=i // 2, col=i % 2)
            p.setTitle(title, size="10pt", bold=True)
            p.setLabel("left", unit)
            p.showGrid(x=True, y=True, alpha=0.25)
            p.getAxis("left").enableAutoSIPrefix(False)
            p.setMouseEnabled(x=interactive, y=False)
            if not interactive:
                p.hideButtons()
            leg = p.addLegend(offset=(6, 2), labelTextSize="8pt")
            leg.setBrush(pg.mkBrush(255, 255, 255, 200))
            for key, name, color in curves:
                pen = (pg.mkPen(TGT_C, width=2, style=QtCore.Qt.PenStyle.DashLine) if color == "tgt"
                       else pg.mkPen(color, width=1.8))
                c = p.plot(pen=pen, name=name, connect="finite")
                c.setClipToView(True)
                c.setDownsampling(auto=True, method="peak")
                self.curves[key] = c
            if key == "err_pitch":
                p.addLine(y=0.0, pen=pg.mkPen("#9a9a95"))
            if self.plots:
                p.setXLink(self.plots[0])
            self.plots.append(p)

    def set_data(self, d):
        t = d["t"]
        for key, c in self.curves.items():
            c.setData(t, d[key])

        self._set_bands(d)

    def _set_bands(self, d):
        for p, item in self._bands:
            p.removeItem(item)
        self._bands.clear()
        t, on = d["t"], d["engaged"] > 0.5
        spans = ([(s, DOWN_BAND) for s in segments(t, on & (d["link"] == LINK_DOWN))]
                 + [(s, ALIGN_BAND) for s in segments(t, on & (d["link"] == LINK_ALIGN))]
                 + [(s, FAULT_BAND) for s in segments(t, d["fault"] > 0)])
        for (a, b), brush in spans:
            for p in self.plots:
                item = pg.LinearRegionItem([a, max(b, a + 0.05)], movable=False, brush=pg.mkBrush(*brush),
                                           pen=pg.mkPen(None))
                item.setZValue(-10)
                p.addItem(item, ignoreBounds=True)
                self._bands.append((p, item))

    def set_events(self, events):
        """events: [(t, etiket)] — dikey çizgi, etiket üst sıradaki panellerde."""
        for p, item in self._events:
            p.removeItem(item)
        self._events.clear()
        merged = []         # birbirine 1 s'den yakın olaylar tek etikette
        for t, label in sorted(events, key=lambda e: e[0]):
            if merged and t - merged[-1][0] < 1.0:
                merged[-1] = (merged[-1][0], merged[-1][1] + " + " + label)
            else:
                merged.append((t, label))
        for k, (t, label) in enumerate(merged):
            pos = (0.95, 0.80, 0.65)[k % 3]     # yakın etiketler üst üste binmesin
            for i, p in enumerate(self.plots):
                line = pg.InfiniteLine(t, angle=90, pen=pg.mkPen(EVENT_C, width=1, style=QtCore.Qt.PenStyle.DotLine),
                                       label=label if i < 2 else None,
                                       labelOpts={"position": pos, "color": EVENT_C, "fill": (255, 255, 255, 200)})
                p.addItem(line, ignoreBounds=True)
                self._events.append((p, line))

    def set_xrange(self, a, b):
        self.plots[0].setXRange(a, b, padding=0.0)
        for p in self.plots:
            p.enableAutoRange(axis="y", enable=True)

    # --- kayıt oynatma imleci ---
    def enable_cursor(self, callback):
        self.on_cursor = callback
        for p in self.plots:
            line = pg.InfiniteLine(0.0, angle=90, movable=True, pen=pg.mkPen("#1a1a19", width=1.5))
            line.sigPositionChanged.connect(self._cursor_moved)
            p.addItem(line, ignoreBounds=True)
            self.cursor_lines.append(line)

    def _cursor_moved(self, line):
        x = line.value()
        self.set_cursor(x)
        if self.on_cursor:
            self.on_cursor(x)

    def set_cursor(self, x):
        for ln in self.cursor_lines:
            if abs(ln.value() - x) > 1e-9:
                ln.blockSignals(True)
                ln.setValue(x)
                ln.blockSignals(False)


def banner_style(bg, pt=11):
    from gcs.theme import banner_style as bs
    return bs(bg, pt)


def mono_font(pt=9):
    f = QtGui.QFont("Consolas")
    f.setPointSize(pt)
    return f


def finite(x, fmt="{:.1f}", none="—"):
    try:
        return fmt.format(x) if x is not None and math.isfinite(x) else none
    except (TypeError, ValueError):
        return none


def header_of(csv_path):
    """Kayıt başlığı (# anahtar=değer ...) → sözlük."""
    with open(csv_path, encoding="utf-8") as f:
        h = f.readline()
    if not h.startswith("#"):
        return {}
    return dict(kv.split("=", 1) for kv in h[1:].split() if "=" in kv)


def section(title):
    return QtWidgets.QGroupBox(title)     # görünüm gcs/theme.py QSS'inde
