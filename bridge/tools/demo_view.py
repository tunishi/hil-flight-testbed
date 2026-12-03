"""
Komisyon gösterisi için canlı pencere: sil_fly.py'nin localhost UDP 5600
yayınını dinler, uçuşun tamamını baştan sona çizer.

Yer istasyonu ayrımını izler: köprü yayınlar, pencere yalnız dinler; kapatılması
ya da takılması uçuşu etkilemez. Kendi yer istasyonu (gcs/) değil, gösteri
penceresi. live_view.py sensör ayrıntısı içindir (son 20 s), bu ise "kart
uçağı uçuruyor, kablo çekilince ne oluyor" sorusuna cevap verir.

Bant renkleri: kırmızı = kart kopuk, kumanda tezgâhta; sarı = kart geri geldi,
filtre havada hizalanıyor, otopilot henüz kapalı.

Kullanım: python bridge/tools/demo_view.py   (uçuştan önce açılabilir; yeni
uçuş gelince kendiliğinden temizlenir)
"""
import argparse
import json
import math
import socket
import sys

import numpy as np
import pyqtgraph as pg
from PyQt6 import QtCore, QtWidgets

PORT = 5600
LINK_DOWN, LINK_OK, LINK_ALIGN = 0, 1, 2
TRUE_C, EST_C, CMD_C, TGT_C = "#2a78d6", "#eb6834", "#1baf7a", "#6b6b66"
DOWN_BAND, ALIGN_BAND = (214, 40, 40, 60), (237, 161, 0, 70)
GRID = 0.25
BANNER = {  # (metin, arka plan)
    "bekle": ("telemetri bekleniyor…", "#6b6b66"),
    "hizala": ("HİZALAMA — filtre başlıyor", "#6b6b66"),
    "kart": ("OTOPİLOT DEVREDE — uçağı STM32F411 kartı uçuruyor", "#0f7a4f"),
    "pc": ("OTOPİLOT DEVREDE — SIL (kod PC'de)", "#1c5cab"),
    "cek": ("ŞİMDİ: KART KABLOSUNU ÇEK", "#d9480f"),
    "kopuk": ("KART KOPUK — {:.0f} s — kumanda test tezgâhında", "#c62828"),
    "hizala2": ("KART GERİ GELDİ — filtre havada hizalanıyor", "#b26a00"),
    "bitti": ("UÇUŞ BİTTİ", "#1c5cab"),
    "bitti_rec": ("UÇUŞ BİTTİ — kart kaybından {:.0f} s'de toparlandı", "#1c5cab"),
}


class Series:
    """Büyüyen dizi; setData için numpy'a tek seferde çevrilir."""

    def __init__(self):
        self.v = []

    def add(self, x):
        self.v.append(x)

    def arr(self):
        return np.array(self.v, dtype=float)


class Viewer(QtWidgets.QMainWindow):
    def __init__(self, font_pt):
        super().__init__()
        self.setWindowTitle("HIL — canlı uçuş")
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", PORT))
        self.sock.setblocking(False)

        pg.setConfigOptions(antialias=True, background="w", foreground="#1a1a19")
        central = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(central)
        lay.setContentsMargins(4, 4, 4, 4)
        self.banner = QtWidgets.QLabel()
        self.banner.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.banner.setWordWrap(True)      # uzun yazı pencereyi genişlemeye zorlamasın
        lay.addWidget(self.banner)
        self.status = QtWidgets.QLabel()
        self.status.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.status.setWordWrap(True)
        self.status.setStyleSheet(f"font: {font_pt}pt 'Consolas'; padding: 2px;")
        lay.addWidget(self.status)
        self.glw = pg.GraphicsLayoutWidget()
        lay.addWidget(self.glw)
        self.setCentralWidget(central)
        self.font_pt = font_pt

        self.plots = []
        self.curves = {}
        tgt = lambda: pg.mkPen(TGT_C, width=2, style=QtCore.Qt.PenStyle.DashLine)  # noqa: E731
        line = lambda c, w=2.0: pg.mkPen(c, width=w)  # noqa: E731
        p = self._plot(0, 0, "İrtifa", "m")
        self._curve(p, "tgt_alt", tgt(), "hedef")
        self._curve(p, "alt", line(TRUE_C), "gerçek (FlightGear)")
        self._curve(p, "est_alt", line(EST_C), "kartın kestirimi")
        p = self._plot(0, 1, "Heading", "°")
        self._curve(p, "tgt_hdg", tgt(), "hedef")
        self._curve(p, "hdg", line(TRUE_C), "gerçek (FlightGear)")
        self._curve(p, "est_hdg", line(EST_C), "kartın kestirimi")
        p = self._plot(1, 0, "Yatış (roll)", "°")
        self._curve(p, "roll_cmd", line(CMD_C, 1.5), "komut")
        self._curve(p, "roll", line(TRUE_C), "gerçek (FlightGear)")
        self._curve(p, "est_roll", line(EST_C), "kartın kestirimi")
        p = self._plot(1, 1, "Hava hızı", "m/s")
        self._curve(p, "tgt_spd", tgt(), "hedef")
        self._curve(p, "ias", line(TRUE_C), "gerçek (FlightGear)")
        self._curve(p, "est_ias", line(EST_C), "kartın kestirimi")
        p = self._plot(2, 0, "Kartın kumandası", "−1…1 / 0…1")
        self._curve(p, "ail", line(TRUE_C, 1.5), "aileron")
        self._curve(p, "ele", line(EST_C, 1.5), "elevator")
        self._curve(p, "thr", line(CMD_C, 1.5), "gaz")
        p = self._plot(2, 1, "Sensör hatası: roll jiroskobu", "°/s")
        self._curve(p, "gyro_err", pg.mkPen((42, 120, 214, 90)), "ölçüm − gerçek")
        p.addLine(y=0.0, pen=pg.mkPen("#6b6b66"))

        self.data = {k: Series() for k in ("t", *self.curves)}
        self.hdg_u = {}          # açıların sürekli (360'ta sıçramayan) son değeri
        self.bands = []
        self.link = None
        self.pull_t = None       # kablo çekme zamanı (sunucu uyarısı)
        self.down_t = None       # son kopma anı
        self.ended = None        # uçuş bitti paketi (toparlanma süreleri)
        self.last = None
        self.dirty = False
        self._set_banner("bekle")

        self.rx = QtCore.QTimer()
        self.rx.timeout.connect(self.receive)
        self.rx.start(20)
        self.draw_t = QtCore.QTimer()
        self.draw_t.timeout.connect(self.draw)
        self.draw_t.start(100)

    def _plot(self, row, col, title, unit):
        p = self.glw.addPlot(row=row, col=col)
        p.setTitle(title, size=f"{self.font_pt + 1}pt", bold=True)
        p.setLabel("left", unit, **{"font-size": f"{self.font_pt}pt"})
        p.showGrid(x=True, y=True, alpha=GRID)
        p.setMouseEnabled(x=False, y=False)    # gösteride yanlışlıkla kaydırıp takibi bozmasın
        p.hideButtons()
        font = QtWidgets.QApplication.font()
        font.setPointSize(self.font_pt - 1)
        p.getAxis("left").setTickFont(font)
        p.getAxis("left").enableAutoSIPrefix(False)
        p.getAxis("bottom").setTickFont(font)
        leg = p.addLegend(offset=(8, 4), labelTextSize=f"{self.font_pt - 1}pt")
        leg.setBrush(pg.mkBrush(255, 255, 255, 210))
        if self.plots:
            p.setXLink(self.plots[0])
        self.plots.append(p)
        return p

    def _curve(self, p, key, pen, name):
        c = p.plot(pen=pen, name=name, connect="finite")
        c.setClipToView(True)
        c.setDownsampling(auto=True, method="peak")
        self.curves[key] = c

    def _set_banner(self, key, *fmt):
        text, bg = BANNER[key]
        text = text.format(*fmt)
        self.banner.setText(text)
        self.banner.setStyleSheet(f"background: {bg}; color: white; font: bold {self.font_pt + 5}pt 'Segoe UI'; "
                                  "padding: 5px; border-radius: 4px;")

    def _reset(self):
        for s in self.data.values():
            s.v.clear()
        for r in self.bands:
            for p, item in zip(self.plots, r["items"]):
                p.removeItem(item)
        self.bands.clear()
        self.hdg_u.clear()
        self.link = None
        self.pull_t = None
        self.down_t = None
        self.ended = None

    def _unwrap(self, key, deg, near=None):
        """Açıyı son değerine en yakın tura getirir (360'ta sıçramasın). İlk
        değer near'a (gerçek heading) yakın başlar ki üç eğri aynı turda kalsın."""
        if not math.isfinite(deg):
            return float("nan")
        last = self.hdg_u.get(key, near)
        val = deg if last is None else last + (deg - last + 180.0) % 360.0 - 180.0
        self.hdg_u[key] = val
        return val

    def _band(self, t, brush):
        items = []
        for p in self.plots:
            item = pg.LinearRegionItem([t, t], movable=False, brush=pg.mkBrush(*brush),
                                       pen=pg.mkPen(None))
            item.setZValue(-10)
            p.addItem(item, ignoreBounds=True)
            items.append(item)
        self.bands.append({"items": items, "open": True})

    def _band_extend(self, t):
        if self.bands and self.bands[-1]["open"]:
            for item in self.bands[-1]["items"]:
                item.setRegion((item.getRegion()[0], t))

    def receive(self):
        while True:
            try:
                raw = self.sock.recv(4096)
            except BlockingIOError:
                return
            except ConnectionResetError:
                continue
            d = json.loads(raw)
            if d.get("bitti"):
                self.ended = d.get("toparlanma", [])
                self.dirty = True
                continue
            if "est" not in d:      # chain_demo'nun yayını, burada gösterilmez
                continue
            t_list = self.data["t"].v
            if t_list and d["t"] < t_list[-1]:
                self._reset()       # yeni uçuş
            self._ingest(d)
            self.dirty = True

    def _ingest(self, d):
        a = self.data
        t = d["t"]
        a["t"].add(t)
        est = d["est"]
        for key, val in (("alt", d["alt"][0]), ("est_alt", est[3]), ("roll", d["roll"]), ("est_roll", est[0]),
                         ("roll_cmd", d["roll_cmd"]), ("ias", d["ias"][0]), ("est_ias", est[4]),
                         ("ail", d["ctl"][0]), ("ele", d["ctl"][1]), ("thr", d["ctl"][3]),
                         ("gyro_err", d["p"][1] - d["p"][0])):
            a[key].add(val)
        on = d["engaged"]
        a["tgt_alt"].add(d["tgt"][0] if on else float("nan"))
        a["tgt_spd"].add(d["tgt"][2] if on else float("nan"))
        a["hdg"].add(self._unwrap("hdg", d["hdg"]))
        near = self.hdg_u["hdg"]
        a["est_hdg"].add(self._unwrap("est_hdg", est[2], near))
        a["tgt_hdg"].add(self._unwrap("tgt_hdg", d["tgt"][1], near) if on else float("nan"))

        if d["link"] != self.link:
            if self.bands and self.bands[-1]["open"]:
                self._band_extend(t)
                self.bands[-1]["open"] = False
            if on and d["link"] == LINK_DOWN:
                self.down_t = t
                self.pull_t = None      # kablo çekildi, uyarı bitti
                self._band(t, DOWN_BAND)
            elif on and d["link"] == LINK_ALIGN:
                self._band(t, ALIGN_BAND)
            self.link = d["link"]
        self._band_extend(t)
        if d.get("kablo") is not None:
            self.pull_t = d["kablo"]
        self.last = d

    def draw(self):
        if not self.dirty:
            return
        self.dirty = False
        t = self.data["t"].arr()
        for key, c in self.curves.items():
            c.setData(t, self.data[key].arr())
        # Zaman ekseni elle: kart kopukken kestirim NaN geliyor ve otomatik eksen hesabı
        # takibi durdurabiliyordu (2026-11-04 provası).
        end = max(float(t[-1]), 1.0)
        self.plots[0].setXRange(0.0, end * 1.02, padding=0.0)
        for p in self.plots:
            p.enableAutoRange(axis="y", enable=True)
        d = self.last
        pull_now = self.pull_t is not None and d["t"] >= self.pull_t and d["link"] == LINK_OK
        fmt = ()
        if self.ended is not None:
            key = "bitti_rec" if self.ended else "bitti"
            fmt = (self.ended[-1],) if self.ended else ()
        elif pull_now:
            key = "cek"
        elif d["link"] == LINK_DOWN and d["engaged"]:
            key = "kopuk"
            fmt = (d["t"] - self.down_t,) if self.down_t is not None else (0.0,)
        elif d["link"] == LINK_ALIGN and d["engaged"]:
            key = "hizala2"
        elif not d["engaged"]:
            key = "hizala"
        else:
            key = "kart" if d["hil"] else "pc"
        self._set_banner(key, *fmt)
        parts = [f"t = {d['t']:5.1f} s"]
        if d["hil"]:
            rtt = f"{d['rtt']:.2f} ms" if d["rtt"] >= 0 and d["link"] == LINK_OK else "—"
            comp = f"{d['comp']:.0f} µs" if d["comp"] >= 0 and d["link"] == LINK_OK else "—"
            parts += [f"gidiş-dönüş {rtt}", f"kart {comp}", f"zaman aşımı {d['lost']}"]
        parts += [f"atlanan {d['skipped']}", f"seed {d['seed']}"]
        if d.get("kablo") is not None:      # sunucu için geri sayım
            parts.append(f"kablo: {d['kablo'] - d['t']:.0f} s")
        self.status.setText("  |  ".join(parts))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--font", type=int, default=10, help="yazı boyutu [pt]; projeksiyon için büyütülebilir")
    args = ap.parse_args()
    app = QtWidgets.QApplication(sys.argv)
    v = Viewer(args.font)
    v.resize(960, 780)
    v.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
