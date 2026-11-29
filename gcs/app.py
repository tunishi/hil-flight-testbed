"""
Kendi yer istasyonumuz (Karar 9): QGroundControl'ün göstermediği her şey.

  Canlı       köprünün yayını (UDP 5600): gerçek ↔ kestirim ↔ hedef, kumanda,
              kestirim hatası, bağlantı/arıza bantları; köprüye emir (UDP 5602):
              hedef adımı, arıza enjeksiyonu, uçuşu bitir
  Senaryolar  tests/senaryolar listesi, olaylar ve kabul kriterleri; seçilenleri
              tests/kosucu.py ile SIL/HIL koşturur, GEÇTİ/KALDI tablosu
  Kayıtlar    uçuş kayıtlarını oynatır, kriterleri kayıttan yeniden hesaplar,
              kampanya sonuçlarını gösterir

Harita ve yapay ufuk QGroundControl'de (MAVLink, köprü yayınlar). Yer istasyonu
kartın seri portuna dokunmaz; kapatılması uçuşu etkilemez.

Kullanım: python gcs/app.py
"""
import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

import pyqtgraph as pg  # noqa: E402
from PyQt6 import QtCore, QtGui, QtWidgets  # noqa: E402

from gcs.live import LiveTab  # noqa: E402
from gcs.replay import ReplayTab  # noqa: E402
from gcs.scenarios import ScenarioTab  # noqa: E402


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("HIL Yer İstasyonu")
        tabs = QtWidgets.QTabWidget()
        self.live = LiveTab()
        self.scen = ScenarioTab()
        self.rep = ReplayTab()
        tabs.addTab(self.live, "Canlı")
        tabs.addTab(self.scen, "Senaryolar")
        tabs.addTab(self.rep, "Kayıtlar")
        self.setCentralWidget(tabs)
        # Koşu başlayınca canlıya geç; bitince kayıt listesi yenilensin.
        self.scen.flight_started.connect(lambda: tabs.setCurrentWidget(self.live))
        self.scen.run_finished.connect(self.rep.reload)
        self.scen.campaign_done.connect(self.rep.select_latest_campaign)
        self.statusBar().showMessage("Köprü yayını: UDP 5600 dinleniyor · emirler: UDP 5602 · "
                                     "harita/yapay ufuk: QGroundControl (UDP 14550)")


def main():
    pg.setConfigOptions(antialias=True, background="w", foreground="#1a1a19")
    app = QtWidgets.QApplication(sys.argv)
    # Açık tema sabit: grafikler beyaz zeminli, Windows karanlık temasında tablolar okunmuyordu.
    app.setStyle("Fusion")
    try:
        app.styleHints().setColorScheme(QtCore.Qt.ColorScheme.Light)
    except AttributeError:      # Qt < 6.8
        pass
    app.setPalette(app.style().standardPalette())
    app.setFont(QtGui.QFont("Segoe UI", 9))
    w = MainWindow()
    w.resize(1500, 920)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
