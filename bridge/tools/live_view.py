"""
Canlı görüntüleyici — chain_demo.py'nin localhost UDP 5600 telemetrisini çizer.

Kendi yer istasyonunun (gcs/, hafta 8-9) ilk denemesi değil, demoya yetecek
kadar küçük bir pencere. Yer istasyonu ayrımını şimdiden izler: köprü yayınlar,
görüntüleyici yalnız dinler; kapatılması köprüyü etkilemez.

Kullanım: python bridge/tools/live_view.py [--pencere 20]
"""
import argparse
import json
import socket
import sys
from collections import deque

import numpy as np
import pyqtgraph as pg
from PyQt6 import QtCore, QtWidgets

PORT = 5600
TRUE_C, MEAS_C, GPS_C = "#c05621", "#2b6cb0", "#2f855a"


class Viewer(QtWidgets.QMainWindow):
    def __init__(self, window_s):
        super().__init__()
        self.setWindowTitle("HIL köprü — canlı sensör akışı")
        self.n = int(window_s * 50)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", PORT))
        self.sock.setblocking(False)
        self.buf = {k: deque(maxlen=self.n) for k in
                    ("t", "p_t", "p_m", "az_t", "az_m", "alt_t", "alt_b", "alt_g", "alt_pt", "ias_t", "ias_m",
                     "roll", "pitch", "rtt")}
        self.last = None
        self.n_ok = self.n_bad = self.n_lost = 0

        pg.setConfigOptions(antialias=True, background="w", foreground="k")
        central = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(central)
        self.status = QtWidgets.QLabel("telemetri bekleniyor (UDP 5600)...")
        self.status.setStyleSheet("font: 11pt 'Consolas'; padding: 4px;")
        lay.addWidget(self.status)
        glw = pg.GraphicsLayoutWidget()
        lay.addWidget(glw)
        self.setCentralWidget(central)

        def plot(row, col, title, unit):
            p = glw.addPlot(row=row, col=col, title=title)
            p.setLabel("left", unit)
            p.showGrid(x=True, y=True, alpha=0.3)
            p.addLegend(offset=(10, 5))
            return p

        pen = lambda c, w=1.0: pg.mkPen(c, width=w)  # noqa: E731
        # Gürültü (~0.05 °/s) p'nin kendisinin yanında görünmez; hatayı çiz.
        p = plot(0, 0, "jiroskop hatası p (ölçüm − gerçek): bias + gürültü", "°/s")
        self.c_p_err = p.plot(pen=pg.mkPen((43, 108, 176, 90)), name="ölçüm − gerçek (ham)")
        self.c_p_bias = p.plot(pen=pen(MEAS_C, 3), name="1 s ortalama = bias")
        p.addLine(y=0.0, pen=pg.mkPen("k"))
        p = plot(0, 1, "özgül ivme f_z", "g")
        self.c_az_m = p.plot(pen=pen(MEAS_C), name="ivmeölçer ölçümü")
        self.c_az_t = p.plot(pen=pen(TRUE_C, 2.5), name="gerçek")
        p = plot(1, 0, "irtifa", "m")
        self.c_alt_b = p.plot(pen=pen(MEAS_C), name="barometre")
        self.c_alt_g = p.plot(pen=pen(GPS_C, 2), stepMode=None, name="GPS (5 Hz, gecikmeli)")
        self.c_alt_t = p.plot(pen=pen(TRUE_C, 2.5), name="gerçek irtifa (MSL)")
        self.c_alt_pt = p.plot(pen=pg.mkPen("k", width=1.5, style=QtCore.Qt.PenStyle.DashLine),
                               name="gerçek basınç irtifası (hatasız barometre)")
        p = plot(1, 1, "hava hızı", "m/s")
        self.c_ias_m = p.plot(pen=pen(MEAS_C), name="pitot")
        self.c_ias_t = p.plot(pen=pen(TRUE_C, 2.5), name="gerçek")
        p = plot(2, 0, "tutum (FlightGear)", "°")
        self.c_roll = p.plot(pen=pen("#2b6cb0", 2), name="roll")
        self.c_pitch = p.plot(pen=pen("#c53030", 2), name="pitch")
        p = plot(2, 1, "kart gidiş-dönüş", "ms")
        self.c_rtt = p.plot(pen=None, symbol="o", symbolSize=3, symbolBrush=MEAS_C, symbolPen=None)
        p.addLine(y=10.0, pen=pg.mkPen("#c53030", style=QtCore.Qt.PenStyle.DashLine))

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update)
        self.timer.start(33)

    def update(self):
        got = False
        while True:
            try:
                data = self.sock.recv(4096)
            except BlockingIOError:
                break
            except ConnectionResetError:
                continue
            d = json.loads(data)
            if self.buf["t"] and d["t"] < self.buf["t"][-1]:
                for b in self.buf.values():   # köprü yeniden başladı
                    b.clear()
            b = self.buf
            b["t"].append(d["t"])
            b["p_t"].append(d["p"][0]); b["p_m"].append(d["p"][1])        # noqa: E702
            b["az_t"].append(d["az"][0]); b["az_m"].append(d["az"][1])    # noqa: E702
            b["alt_t"].append(d["alt"][0]); b["alt_b"].append(d["alt"][1]); b["alt_g"].append(d["alt"][2])  # noqa: E702
            b["alt_pt"].append(d["alt"][3])
            b["ias_t"].append(d["ias"][0]); b["ias_m"].append(d["ias"][1])  # noqa: E702
            b["roll"].append(d["roll"]); b["pitch"].append(d["pitch"])    # noqa: E702
            b["rtt"].append(d["rtt"] if d["rtt"] >= 0 else float("nan"))
            if d["ok"] == 1:
                self.n_ok += 1
            elif d["ok"] == 2:
                self.n_bad += 1
            self.last = d
            got = True
        if not got:
            return
        b = self.buf
        t = list(b["t"])
        err = [m - g for m, g in zip(b["p_m"], b["p_t"])]
        self.c_p_err.setData(t, err)
        k = 50   # telemetri 50 Hz: 1 s
        if len(err) >= k:
            self.c_p_bias.setData(t[k - 1:], np.convolve(err, np.ones(k) / k, "valid"))
        for curve, key in ((self.c_az_m, "az_m"),
                           (self.c_az_t, "az_t"), (self.c_alt_b, "alt_b"), (self.c_alt_g, "alt_g"),
                           (self.c_alt_t, "alt_t"), (self.c_alt_pt, "alt_pt"), (self.c_ias_m, "ias_m"), (self.c_ias_t, "ias_t"),
                           (self.c_roll, "roll"), (self.c_pitch, "pitch"), (self.c_rtt, "rtt")):
            curve.setData(t, list(b[key]))
        d = self.last
        card = ("kart yok" if d["ok"] < 0 else
                f"kart: bit bit doğru {self.n_ok}  yanlış {self.n_bad}  kayıp {d['lost']}  "
                f"gidiş-dönüş {d['rtt']:.2f} ms  kart hesap {d['comp']:.0f} µs")
        self.status.setText(f"seed {d['seed']}   t = {d['t']:7.1f} s   atlanan tik {d['skipped']}   |   {card}"
                            f"   (yalnız gösterilen 50 Hz örnekler sayılır)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pencere", type=float, default=20.0, help="gosterilen zaman penceresi [s]")
    args = ap.parse_args()
    app = QtWidgets.QApplication(sys.argv)
    v = Viewer(args.pencere)
    v.resize(1400, 900)
    v.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
