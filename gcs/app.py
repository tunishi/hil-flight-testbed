"""
Kendi yer istasyonumuz (Karar 9): QGroundControl'ün göstermediği her şey.

  Uçuş        uçuşu başlatır (serbest ya da tek senaryo; FG + QGC'yi açıp dizer),
              köprünün yayınını (UDP 5600) iki uçak ekranında (kartın kestirimi ↔
              gerçek) ve grafiklerde gösterir; köprüye emir (UDP 5602): hedef
              adımı, arıza enjeksiyonu, uçuşu bitir
  Senaryolar  tests/senaryolar listesi, olaylar ve kabul kriterleri; seçilenleri
              tests/kosucu.py ile SIL/HIL koşturur, GEÇTİ/KALDI tablosu
  Kayıtlar    uçuş kayıtlarını oynatır, kriterleri kayıttan yeniden hesaplar,
              kampanya sonuçlarını gösterir

Harita QGroundControl'de (MAVLink, köprü yayınlar). Yer istasyonu kartın seri
portuna dokunmaz; kapatılması uçuşu etkilemez (başlattığı uçuş sürer).

Kullanım: python gcs/app.py  (ya da gcs\\yer_istasyonu.bat)
"""
import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import pyqtgraph as pg  # noqa: E402
from PyQt6 import QtCore, QtWidgets  # noqa: E402

from gcs import theme  # noqa: E402
from gcs.live import LiveTab  # noqa: E402
from gcs.replay import ReplayTab  # noqa: E402
from gcs.runner import FlightRunner  # noqa: E402
from gcs.scenarios import ScenarioTab  # noqa: E402


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("HIL Yer İstasyonu")
        self.runner = FlightRunner(self)

        root = QtWidgets.QWidget()
        root.setObjectName("root")
        v = QtWidgets.QVBoxLayout(root)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(0)

        head = QtWidgets.QWidget()
        head.setStyleSheet(f"background: {theme.CARD}; border-bottom: 1px solid {theme.LINE};")
        hl = QtWidgets.QHBoxLayout(head)
        hl.setContentsMargins(14, 8, 14, 0)
        title = QtWidgets.QLabel("HIL Yer İstasyonu")
        title.setStyleSheet("font: 600 12pt 'Segoe UI'; border: none;")
        sub = QtWidgets.QLabel("FlightGear → köprü → STM32F411 → FlightGear")
        sub.setStyleSheet(f"color: {theme.MUTED}; border: none;")
        hl.addWidget(title)
        hl.addSpacing(10)
        hl.addWidget(sub)
        hl.addStretch(1)
        self.bar = QtWidgets.QTabBar()
        self.bar.setDrawBase(False)
        self.bar.setExpanding(False)
        self.bar.setStyleSheet("border: none;")
        hl.addWidget(self.bar, 0, QtCore.Qt.AlignmentFlag.AlignBottom)
        v.addWidget(head)
        self.stack = QtWidgets.QStackedWidget()
        self.bar.currentChanged.connect(self.stack.setCurrentIndex)

        self.live = LiveTab(self.runner)
        self.scen = ScenarioTab(self.runner)
        self.rep = ReplayTab()
        for w, name in ((self.live, "Uçuş"), (self.scen, "Senaryolar"), (self.rep, "Kayıtlar")):
            self.stack.addWidget(w)
            self.bar.addTab(name)
        v.addWidget(self.stack, 1)
        self.setCentralWidget(root)

        # Kampanya başlayınca uçuşa geç; koşu bitince kayıt listesi yenilensin.
        self.scen.flight_started.connect(lambda: self.bar.setCurrentIndex(0))
        self.runner.finished.connect(lambda *_: self.rep.reload())
        self.scen.campaign_done.connect(self.rep.select_latest_campaign)
        self.live.scenario_done.connect(self.rep.select_latest_campaign)
        self.statusBar().showMessage("köprü yayını UDP 5600 · emirler UDP 5602 · harita QGroundControl (UDP 14550)")


def main():
    pg.setConfigOptions(antialias=True, background="w", foreground="#1a1a19")
    app = QtWidgets.QApplication(sys.argv)
    # Açık tema sabit: grafikler beyaz zeminli, Windows karanlık temasında tablolar okunmuyordu.
    try:
        app.styleHints().setColorScheme(QtCore.Qt.ColorScheme.Light)
    except AttributeError:      # Qt < 6.8
        pass
    theme.apply(app)
    w = MainWindow()
    w.resize(1500, 920)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
