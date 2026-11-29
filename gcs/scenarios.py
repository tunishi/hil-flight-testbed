"""
Senaryolar sekmesi: tests/senaryolar/*.yaml listesi, ayrıntısı (olaylar, kabul
kriterleri), seçilenleri SIL ya da HIL'de koşturma.

Koşum tests/kosucu.py'dir (komut satırındakiyle aynı; kampanya buradan
tıklanarak değil kosucu ile koşulur kuralı bozulmaz, arayüz yalnız onu çağırır).
Sonuç tablosu bitince burada gösterilir ve Kayıtlar sekmesinde açılabilir.
"Serbest uçuş" senaryosuz bir sil_fly.py uçuşudur: canlı sekmeden emirle
yönetilir (demo ve deneme için).
"""
import csv
import glob
import os
import re
import subprocess
import sys

from PyQt6 import QtCore, QtGui, QtWidgets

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

    def __init__(self, parent=None):
        super().__init__(parent)
        self.proc = None
        self.abort = False
        self.out_dir = None

        lay = QtWidgets.QHBoxLayout(self)
        # sol: liste
        left = QtWidgets.QVBoxLayout()
        left.addWidget(QtWidgets.QLabel("Senaryolar (tests/senaryolar) — koşturmak için işaretle"))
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
        fg = QtWidgets.QPushButton("FlightGear'ı aç")
        fg.setToolTip("flightgear/start_fg.py --ucak <seçili uçak>; açılması ~1 dk")
        fg.clicked.connect(self._open_fg)
        g.addWidget(fg, 2, 0, 1, 2)
        self.run_btn = QtWidgets.QPushButton("İşaretlileri koş (kampanya)")
        self.run_btn.setStyleSheet("font-weight: bold; padding: 6px;")
        self.run_btn.clicked.connect(self.run_campaign)
        g.addWidget(self.run_btn, 3, 0, 1, 2)
        self.free_btn = QtWidgets.QPushButton("Serbest uçuş (emirle, Canlı sekmeden)")
        self.free_btn.clicked.connect(self.run_free)
        g.addWidget(self.free_btn, 4, 0, 1, 2)
        self.stop_btn = QtWidgets.QPushButton("Durdur")
        self.stop_btn.setEnabled(False)
        self.stop_btn.clicked.connect(self.stop)
        g.addWidget(self.stop_btn, 5, 0, 1, 2)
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
        dl.addWidget(QtWidgets.QLabel("Kabul kriterleri (koşudan önce yazılır, sonradan değiştirilmez)"))
        dl.addWidget(self.crit, 2)
        right.addWidget(det)

        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setFont(mono_font(8))
        self.log.setMaximumBlockCount(5000)
        right.addWidget(self.log)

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

    def _open_fg(self):
        subprocess.Popen([sys.executable, os.path.join(ROOT, "flightgear", "start_fg.py"),
                          "--ucak", self.ucak.currentText()], cwd=ROOT,
                         creationflags=subprocess.CREATE_NEW_CONSOLE)
        self.log.appendPlainText(f"FlightGear açılıyor ({self.ucak.currentText()}); hazır olması ~1 dk.")

    def run_campaign(self):
        paths = self._checked()
        if not paths:
            QtWidgets.QMessageBox.information(self, "Senaryo yok", "Koşturmak için en az bir senaryo işaretle.")
            return
        args = [os.path.join(ROOT, "tests", "kosucu.py"), "--ucak", self.ucak.currentText()]
        if self.mode_hil.isChecked():
            args.append("--hil")
        args += [os.path.splitext(os.path.basename(p))[0] for p in paths]
        self._start(args, f"kampanya: {len(paths)} senaryo")

    def run_free(self):
        args = [os.path.join(ROOT, "bridge", "tools", "sil_fly.py"), "--ucak", self.ucak.currentText(),
                "--sure", "0", "--irtifa-adim", "-1", "--heading-adim", "-1", "--fg-reset", "--hazirlikta-duzle"]
        if self.mode_hil.isChecked():
            args.append("--hil")
        self._start(args, "serbest uçuş (bitirmek için Canlı > Uçuşu bitir)")

    def _start(self, args, label):
        if self.proc is not None:
            return
        self.abort = False
        self.out_dir = None
        self.log.clear()
        self.log.appendPlainText(f"== {label}\n$ python {' '.join(os.path.relpath(a, ROOT) if os.path.isabs(a) else a for a in args)}\n")
        p = QtCore.QProcess(self)
        env = QtCore.QProcessEnvironment.systemEnvironment()
        env.insert("PYTHONIOENCODING", "utf-8")
        env.insert("PYTHONUNBUFFERED", "1")
        p.setProcessEnvironment(env)
        p.setWorkingDirectory(ROOT)
        p.setProcessChannelMode(QtCore.QProcess.ProcessChannelMode.MergedChannels)
        p.readyReadStandardOutput.connect(self._read)
        p.finished.connect(self._finished)
        self.proc = p
        self._busy(True)
        p.start(sys.executable, ["-u", *args])
        self.flight_started.emit()

    def _busy(self, on):
        self.run_btn.setEnabled(not on)
        self.free_btn.setEnabled(not on)
        self.stop_btn.setEnabled(on)

    def _read(self):
        text = bytes(self.proc.readAllStandardOutput()).decode("utf-8", errors="replace")
        for line in text.splitlines():
            self.log.appendPlainText(line)
            m = re.search(r"Sonuc: (data[\\/]kampanya[\\/]\S+)", line)
            if m:
                self.out_dir = os.path.join(ROOT, m.group(1))
            if self.abort and line.startswith("=== ["):
                self._kill()     # durdurulmuş kampanya bir sonraki senaryoya geçmesin

    def stop(self):
        """Köprüye "bitir" emri: uçuş kaydını yazıp kapanır. Kampanyada sonraki senaryo başlatılmaz."""
        import json
        import socket
        from gcs.common import CMD_ADDR
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(json.dumps({"cmd": "stop"}).encode(), CMD_ADDR)
        self.abort = True
        self.log.appendPlainText("\n== durdur: köprüye bitir emri yollandı (kayıt yazılıyor)")
        # Köprü henüz uçuşa başlamadıysa (FG bekleniyor vb.) emir boşa gider; 15 s sonra zorla kapat.
        QtCore.QTimer.singleShot(15000, lambda: self.proc is not None and self.abort and self._kill())

    def _kill(self):
        if self.proc is None:
            return
        subprocess.run(["taskkill", "/PID", str(self.proc.processId()), "/T", "/F"],
                       capture_output=True)
        self.log.appendPlainText("== süreç durduruldu")

    def _finished(self, code, _status):
        self._read()
        self.proc = None
        self._busy(False)
        self.log.appendPlainText(f"\n== bitti (çıkış {code})")
        self.run_finished.emit()
        if self.out_dir and os.path.exists(os.path.join(self.out_dir, "sonuc.csv")):
            self.show_result(self.out_dir)
            self.campaign_done.emit(self.out_dir)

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
