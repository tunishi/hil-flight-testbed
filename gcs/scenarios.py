"""
Senaryolar sekmesi: tests/senaryolar/*.yaml listesi, ayrıntısı (olaylar, kabul
kriterleri), seçilenleri SIL ya da HIL'de koşturma.

Koşum tests/kosucu.py'dir (komut satırındakiyle aynı; kampanya buradan
tıklanarak değil kosucu ile koşulur kuralı bozulmaz, arayüz yalnız onu çağırır).
Sonuç tablosu bitince burada gösterilir ve Kayıtlar sekmesinde açılabilir.
Tek uçuş (serbest ya da tek senaryo) Uçuş sekmesinden başlatılır; ikisi aynı
süreç yöneticisini (gcs/runner.py) paylaşır, aynı anda tek koşu.
"""
import csv
import glob
import os

from PyQt6 import QtCore, QtGui, QtWidgets

from gcs import runner as rn
from gcs.common import ROOT, mono_font, section

import aircraft  # noqa: E402
from bridge import scenario as scn  # noqa: E402
from tests import kriterler  # noqa: E402

SCN_DIR = os.path.join(ROOT, "tests", "senaryolar")
OK_BG, BAD_BG = QtGui.QColor("#d8f0e3"), QtGui.QColor("#f8d7d7")

EVENT_TXT = {
    "altitude_step": lambda e: f"irtifa adımı {e.value:+g} m",
    "heading_step": lambda e: f"heading adımı {e.value:+g}°",
    "airspeed_step": lambda e: f"hız adımı {e.value:+g} m/s",
    "gyro_bias": lambda e: f"jiro bias {e.value:+g} °/s ({e.axis}), kalıcı",
    "gps_loss": lambda e: f"GPS kaybı {e.duration:g} s",
    "imu_freeze": lambda e: f"IMU donması {e.duration:g} s",
    "gyro_saturation": lambda e: f"jiro doygunluğu ±{e.value:g} °/s" + _dur(e),
    "actuator_stuck": lambda e: f"{e.axis} kilitli" + _dur(e),
    "packet_loss": lambda e: f"paket kaybı %{e.value:g}" + _dur(e),
    "packet_delay": lambda e: f"paket gecikmesi {e.value:g} ms" + _dur(e),
    "crc_error": lambda e: f"bozuk CRC %{e.value:g}" + _dur(e),
}


def _dur(e):
    return f", {e.duration:g} s" if e.duration > 0 else ", kalıcı"


def event_text(e):
    return EVENT_TXT[e.type](e)


class ScenarioTab(QtWidgets.QWidget):
    campaign_done = QtCore.pyqtSignal(str)     # kampanya klasörü
    flight_started = QtCore.pyqtSignal()
    run_finished = QtCore.pyqtSignal()

    def __init__(self, runner, parent=None):
        super().__init__(parent)
        self.runner = runner
        self.mine = False          # koşuyu bu sekme mi başlattı

        lay = QtWidgets.QHBoxLayout(self)
        # sol: liste
        left = QtWidgets.QVBoxLayout()
        head = QtWidgets.QLabel("Senaryolar (tests/senaryolar) — koşturmak için işaretle")
        head.setWordWrap(True)   # uzun etiket pencereyi genişletmesin (gösteri düzeni)
        left.addWidget(head)
        self.list = QtWidgets.QListWidget()
        self.list.currentItemChanged.connect(self._show)
        left.addWidget(self.list, 1)
        r = QtWidgets.QHBoxLayout()
        for txt, state in (("hepsi", True), ("hiçbiri", False)):
            b = QtWidgets.QPushButton(txt)
            b.clicked.connect(lambda _, s=state: self._check_all(s))
            r.addWidget(b)
        b = QtWidgets.QPushButton("yenile")
        b.clicked.connect(self.reload)
        r.addWidget(b)
        left.addLayout(r)

        run = section("Koşum")
        g = QtWidgets.QGridLayout(run)
        self.ucak = QtWidgets.QComboBox()
        self.ucak.addItems(aircraft.names())
        self.ucak.setCurrentText("rascal110")
        g.addWidget(QtWidgets.QLabel("uçak"), 0, 0)
        g.addWidget(self.ucak, 0, 1)
        self.mode_sil = QtWidgets.QRadioButton("SIL (PC)")
        self.mode_hil = QtWidgets.QRadioButton("HIL (kart)")
        self.mode_sil.setChecked(True)
        g.addWidget(self.mode_sil, 1, 0)
        g.addWidget(self.mode_hil, 1, 1)
        note = QtWidgets.QLabel("FlightGear açık olmalı. Tek uçuş için Uçuş sekmesi.")
        note.setWordWrap(True)
        note.setStyleSheet("color: #6b6b66;")
        g.addWidget(note, 2, 0, 1, 2)
        self.run_btn = QtWidgets.QPushButton("İşaretlileri koş (kampanya)")
        self.run_btn.setObjectName("primary")
        self.run_btn.clicked.connect(self.run_campaign)
        g.addWidget(self.run_btn, 3, 0, 1, 2)
        self.stop_btn = QtWidgets.QPushButton("Durdur")
        self.stop_btn.setEnabled(False)
        self.stop_btn.clicked.connect(self.runner.stop)
        g.addWidget(self.stop_btn, 4, 0, 1, 2)
        left.addWidget(run)
        leftw = QtWidgets.QWidget()
        leftw.setLayout(left)
        leftw.setFixedWidth(320)
        lay.addWidget(leftw)

        # sağ: ayrıntı + günlük + sonuç
        right = QtWidgets.QSplitter(QtCore.Qt.Orientation.Vertical)
        det = QtWidgets.QWidget()
        dl = QtWidgets.QVBoxLayout(det)
        dl.setContentsMargins(0, 0, 0, 0)
        self.title = QtWidgets.QLabel()
        self.title.setStyleSheet("font: bold 13pt 'Segoe UI';")
        self.title.setWordWrap(True)
        dl.addWidget(self.title)
        self.desc = QtWidgets.QLabel()
        self.desc.setWordWrap(True)
        dl.addWidget(self.desc)
        self.events = QtWidgets.QTableWidget(0, 2)
        self.events.setHorizontalHeaderLabels(["t [s]", "olay"])
        self.events.horizontalHeader().setStretchLastSection(True)
        self.events.verticalHeader().hide()
        self.events.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        dl.addWidget(QtWidgets.QLabel("Olaylar"))
        dl.addWidget(self.events, 1)
        self.crit = QtWidgets.QTableWidget(0, 2)
        self.crit.setHorizontalHeaderLabels(["kabul kriteri", "eşik"])
        self.crit.horizontalHeader().setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeMode.Stretch)
        self.crit.verticalHeader().hide()
        self.crit.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        crit_lab = QtWidgets.QLabel("Kabul kriterleri (koşudan önce yazılır, sonradan değiştirilmez)")
        crit_lab.setWordWrap(True)
        dl.addWidget(crit_lab)
        dl.addWidget(self.crit, 2)
        right.addWidget(det)

        logw = QtWidgets.QWidget()
        lv = QtWidgets.QVBoxLayout(logw)
        lv.setContentsMargins(0, 0, 0, 0)
        self.log_btn = QtWidgets.QPushButton("▸ koşum günlüğü")
        self.log_btn.setObjectName("quiet")
        self.log_btn.setCheckable(True)
        lv.addWidget(self.log_btn)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setFont(mono_font(8))
        self.log.setMaximumBlockCount(5000)
        self.log.setVisible(False)
        lv.addWidget(self.log, 1)
        self.log_btn.toggled.connect(lambda on: (self.log.setVisible(on),
                                                 self.log_btn.setText(("▾" if on else "▸") + " koşum günlüğü")))
        right.addWidget(logw)

        res = QtWidgets.QWidget()
        rl = QtWidgets.QVBoxLayout(res)
        rl.setContentsMargins(0, 0, 0, 0)
        self.res_title = QtWidgets.QLabel("Sonuç: —")
        self.res_title.setStyleSheet("font-weight: bold;")
        rl.addWidget(self.res_title)
        self.result = QtWidgets.QTableWidget(0, 5)
        self.result.setHorizontalHeaderLabels(["senaryo", "kriter", "ölçülen", "eşik", "sonuç"])
        self.result.horizontalHeader().setSectionResizeMode(1, QtWidgets.QHeaderView.ResizeMode.Stretch)
        self.result.verticalHeader().hide()
        self.result.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        rl.addWidget(self.result)
        right.addWidget(res)
        right.setSizes([380, 220, 260])
        lay.addWidget(right, 1)

        self.reload()
        runner.output.connect(self._line)
        runner.phase_changed.connect(lambda ph: self._busy(bool(ph)))
        runner.finished.connect(self._finished)

    # --- liste ---
    def reload(self):
        checked = {self.list.item(i).data(QtCore.Qt.ItemDataRole.UserRole)
                   for i in range(self.list.count())
                   if self.list.item(i).checkState() == QtCore.Qt.CheckState.Checked}
        self.list.clear()
        for p in sorted(glob.glob(os.path.join(SCN_DIR, "*.yaml"))):
            try:
                sc = scn.load(p)
                txt = f"{sc.name}  ({sc.duration:.0f} s)"
            except Exception as exc:  # bozuk dosya listeyi düşürmesin
                txt = f"{os.path.basename(p)}  (OKUNAMADI: {exc})"
            it = QtWidgets.QListWidgetItem(txt)
            it.setData(QtCore.Qt.ItemDataRole.UserRole, p)
            it.setFlags(it.flags() | QtCore.Qt.ItemFlag.ItemIsUserCheckable)
            it.setCheckState(QtCore.Qt.CheckState.Checked if p in checked else QtCore.Qt.CheckState.Unchecked)
            self.list.addItem(it)
        if self.list.count():
            self.list.setCurrentRow(0)

    def _check_all(self, on):
        st = QtCore.Qt.CheckState.Checked if on else QtCore.Qt.CheckState.Unchecked
        for i in range(self.list.count()):
            self.list.item(i).setCheckState(st)

    def _show(self, item, _prev=None):
        if item is None:
            return
        try:
            sc = scn.load(item.data(QtCore.Qt.ItemDataRole.UserRole))
        except Exception as exc:
            self.title.setText(f"okunamadı: {exc}")
            return
        self.title.setText(f"{sc.name} — {sc.duration:.0f} s, seed {sc.seed}")
        self.desc.setText(sc.description)
        self.events.setRowCount(len(sc.events))
        for r, e in enumerate(sc.events):
            self.events.setItem(r, 0, QtWidgets.QTableWidgetItem(f"{e.t:g}"))
            self.events.setItem(r, 1, QtWidgets.QTableWidgetItem(event_text(e)))
        self.crit.setRowCount(len(sc.criteria))
        for r, c in enumerate(sc.criteria):
            lim = f"<= {c['max']:g}" if "max" in c else f">= {c['min']:g}"
            self.crit.setItem(r, 0, QtWidgets.QTableWidgetItem(kriterler.describe(c)))
            self.crit.setItem(r, 1, QtWidgets.QTableWidgetItem(lim))
        self.events.resizeColumnToContents(0)

    # --- koşum ---
    def _checked(self):
        return [self.list.item(i).data(QtCore.Qt.ItemDataRole.UserRole) for i in range(self.list.count())
                if self.list.item(i).checkState() == QtCore.Qt.CheckState.Checked]

    def run_campaign(self):
        paths = self._checked()
        if not paths:
            QtWidgets.QMessageBox.information(self, "Senaryo yok", "Koşturmak için en az bir senaryo işaretle.")
            return
        step = rn.scenario_step(self.ucak.currentText(), self.mode_hil.isChecked(),
                                [os.path.splitext(os.path.basename(p))[0] for p in paths], mavlink=False)
        self.log.clear()
        self.mine = self.runner.start([step], f"kampanya: {len(paths)} senaryo")
        if self.mine:
            self.flight_started.emit()

    def _busy(self, on):
        self.run_btn.setEnabled(not on)
        self.stop_btn.setEnabled(on)

    def _line(self, line):
        self.log.appendPlainText(line)

    def _finished(self, code, out_dir):
        self.run_finished.emit()
        if out_dir:
            self.show_result(out_dir)
            if self.mine:
                self.campaign_done.emit(out_dir)
        self.mine = False

    def show_result(self, out_dir):
        fill_result_table(self.result, os.path.join(out_dir, "sonuc.csv"))
        rows = self.result.rowCount()
        ok = sum(self.result.item(r, 4).text().endswith("GEÇTİ") for r in range(rows))
        self.res_title.setText(f"Sonuç: {os.path.relpath(out_dir, ROOT)} — {ok} / {rows} kriter geçti")


def fill_result_table(table, csv_path, with_record=False):
    """Kampanya sonuc.csv → tablo. with_record: kayıt sütunu da (Kayıtlar sekmesi)."""
    with open(csv_path, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    cols = ["senaryo", "kriter", "deger", "esik", "sonuc"] + (["kayit"] if with_record else [])
    table.setColumnCount(len(cols))
    table.setHorizontalHeaderLabels(["senaryo", "kriter", "ölçülen", "eşik", "sonuç"] + (["kayıt"] if with_record else []))
    table.setRowCount(len(rows))
    for r, row in enumerate(rows):
        ok = row["sonuc"] == "GEÇTİ"
        for c, k in enumerate(cols):
            v = row[k]
            if k == "deger":
                try:
                    x = float(v)
                    v = "olmadı" if x == float("inf") else (f"{x:.2f}" if abs(x) < 100 else f"{x:.0f}")
                except ValueError:
                    pass
            if k == "sonuc":
                v = ("✅ " if ok else "❌ ") + v
            it = QtWidgets.QTableWidgetItem(v)
            it.setBackground(OK_BG if ok else BAD_BG)
            it.setForeground(QtGui.QColor("#1a1a19"))
            table.setItem(r, c, it)
    table.resizeColumnToContents(0)
    return rows
