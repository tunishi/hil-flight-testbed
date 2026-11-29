"""
Kayıtlar sekmesi: uçuş kayıtları (data/sil, data/hil) ve kampanyalar
(data/kampanya). Bir uçuş açılınca tamamı çizilir, imleç/oynatma ile içinde
gezilir; kayıt bir senaryoyla uçulduysa kabul kriterleri kayıttan yeniden
değerlendirilir (kosucu --degerlendir ile aynı hesap, tests/kriterler.py).

Değerlendirmede olaylar senaryo dosyasından değil kaydın başlığından alınır:
uçuş sırasında yer istasyonundan verilen emirler de oradadır.
"""
import glob
import json
import os

import numpy as np
from PyQt6 import QtCore, QtGui, QtWidgets

from gcs.common import (LINK_ALIGN, LINK_DOWN, ROOT, FlightPlots, fault_text, finite, from_csv, header_of,
                        mono_font, section)
from gcs.scenarios import OK_BG, BAD_BG, event_text, fill_result_table

from bridge import scenario as scn  # noqa: E402
from tests import kriterler  # noqa: E402

SCN_DIR = os.path.join(ROOT, "tests", "senaryolar")
MAX_FLIGHTS = 300
SPEEDS = (1, 2, 5, 10, 20)


class ReplayTab(QtWidgets.QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.data = None
        self.header = {}
        self.events = []

        lay = QtWidgets.QHBoxLayout(self)
        split = QtWidgets.QSplitter()
        lay.addWidget(split)

        # sol: ağaç
        left = QtWidgets.QWidget()
        ll = QtWidgets.QVBoxLayout(left)
        ll.setContentsMargins(0, 0, 0, 0)
        self.filter = QtWidgets.QLineEdit()
        self.filter.setPlaceholderText("süz (ör. hil, irtifa_adim, 20261118)")
        self.filter.textChanged.connect(self._apply_filter)
        ll.addWidget(self.filter)
        self.tree = QtWidgets.QTreeWidget()
        self.tree.setHeaderLabels(["kayıt", "senaryo"])
        self.tree.itemActivated.connect(self._open_item)
        self.tree.itemClicked.connect(self._open_item)
        ll.addWidget(self.tree, 1)
        b = QtWidgets.QPushButton("yenile")
        b.clicked.connect(self.reload)
        ll.addWidget(b)
        split.addWidget(left)

        # sağ: yığın (uçuş görünümü / kampanya görünümü)
        self.stack = QtWidgets.QStackedWidget()
        split.addWidget(self.stack)
        split.setSizes([330, 1100])

        self.empty = QtWidgets.QLabel("Soldan bir uçuş kaydı ya da kampanya seç.")
        self.empty.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.stack.addWidget(self.empty)

        # uçuş görünümü
        fv = QtWidgets.QWidget()
        fl = QtWidgets.QVBoxLayout(fv)
        fl.setContentsMargins(0, 0, 0, 0)
        self.head = QtWidgets.QLabel()
        self.head.setWordWrap(True)
        self.head.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        fl.addWidget(self.head)
        body = QtWidgets.QSplitter(QtCore.Qt.Orientation.Vertical)
        top = QtWidgets.QWidget()
        tl = QtWidgets.QHBoxLayout(top)
        tl.setContentsMargins(0, 0, 0, 0)
        self.plots = FlightPlots(interactive=True)
        self.plots.enable_cursor(self._cursor)
        tl.addWidget(self.plots, 1)
        self.readout = QtWidgets.QLabel()
        self.readout.setFont(mono_font(9))
        self.readout.setAlignment(QtCore.Qt.AlignmentFlag.AlignTop)
        self.readout.setFixedWidth(250)
        rb = section("İmleçte")
        QtWidgets.QVBoxLayout(rb).addWidget(self.readout)
        rb.setFixedWidth(270)
        tl.addWidget(rb)
        body.addWidget(top)

        bottom = QtWidgets.QWidget()
        bl = QtWidgets.QVBoxLayout(bottom)
        bl.setContentsMargins(0, 0, 0, 0)
        ctl = QtWidgets.QHBoxLayout()
        self.play = QtWidgets.QPushButton("▶ oynat")
        self.play.setCheckable(True)
        self.play.toggled.connect(self._toggle_play)
        ctl.addWidget(self.play)
        self.speed = QtWidgets.QComboBox()
        self.speed.addItems([f"{s}×" for s in SPEEDS])
        self.speed.setCurrentIndex(2)
        ctl.addWidget(self.speed)
        self.slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        self.slider.valueChanged.connect(lambda v: self._cursor(v / 10.0, from_slider=True))
        ctl.addWidget(self.slider, 1)
        self.tlabel = QtWidgets.QLabel("t = —")
        self.tlabel.setFont(mono_font(9))
        ctl.addWidget(self.tlabel)
        allb = QtWidgets.QPushButton("tümünü göster")
        allb.clicked.connect(self._show_all)
        ctl.addWidget(allb)
        bl.addLayout(ctl)
        self.crit_title = QtWidgets.QLabel()
        self.crit_title.setStyleSheet("font-weight: bold;")
        bl.addWidget(self.crit_title)
        self.crit = QtWidgets.QTableWidget(0, 4)
        self.crit.setHorizontalHeaderLabels(["kriter", "ölçülen", "eşik", "sonuç"])
        self.crit.horizontalHeader().setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeMode.Stretch)
        self.crit.verticalHeader().hide()
        self.crit.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        bl.addWidget(self.crit)
        body.addWidget(bottom)
        body.setSizes([620, 220])
        fl.addWidget(body, 1)
        self.stack.addWidget(fv)
        self.flight_view = fv

        # kampanya görünümü
        cv = QtWidgets.QWidget()
        cl = QtWidgets.QVBoxLayout(cv)
        cl.setContentsMargins(0, 0, 0, 0)
        self.camp_title = QtWidgets.QLabel()
        self.camp_title.setStyleSheet("font: bold 12pt 'Segoe UI';")
        cl.addWidget(self.camp_title)
        cl.addWidget(QtWidgets.QLabel("Satıra çift tıkla: o uçuşun kaydı açılır."))
        self.camp = QtWidgets.QTableWidget()
        self.camp.verticalHeader().hide()
        self.camp.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        self.camp.cellDoubleClicked.connect(self._camp_open)
        cl.addWidget(self.camp, 1)
        self.stack.addWidget(cv)
        self.camp_view = cv

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.cursor_t = 0.0
        self.reload()

    # --- ağaç ---
    def reload(self):
        self.tree.clear()
        camps = QtWidgets.QTreeWidgetItem(["Kampanyalar", ""])
        for d in sorted(glob.glob(os.path.join(ROOT, "data", "kampanya", "*")), reverse=True):
            if os.path.exists(os.path.join(d, "sonuc.csv")):
                it = QtWidgets.QTreeWidgetItem([os.path.basename(d), ""])
                it.setData(0, QtCore.Qt.ItemDataRole.UserRole, ("kampanya", d))
                camps.addChild(it)
        flights = QtWidgets.QTreeWidgetItem(["Uçuşlar (son %d)" % MAX_FLIGHTS, ""])
        files = glob.glob(os.path.join(ROOT, "data", "sil", "sil_*.csv")) + \
            glob.glob(os.path.join(ROOT, "data", "hil", "hil_seed*.csv"))
        files = sorted(files, key=lambda p: os.path.basename(p)[-19:], reverse=True)[:MAX_FLIGHTS]
        for p in files:
            try:
                h = header_of(p)
            except (OSError, UnicodeDecodeError, ValueError):
                h = {}
            it =QtWidgets.QTreeWidgetItem([os.path.basename(p)[:-4], h.get("senaryo", "")])
            it.setData(0, QtCore.Qt.ItemDataRole.UserRole, ("ucus", p))
            flights.addChild(it)
        self.tree.addTopLevelItem(camps)
        self.tree.addTopLevelItem(flights)
        camps.setExpanded(True)
        flights.setExpanded(True)
        self.tree.resizeColumnToContents(0)
        self._apply_filter(self.filter.text())

    def _apply_filter(self, text):
        words = text.lower().split()
        for i in range(self.tree.topLevelItemCount()):
            top = self.tree.topLevelItem(i)
            for j in range(top.childCount()):
                it = top.child(j)
                s = (it.text(0) + " " + it.text(1)).lower()
                it.setHidden(not all(w in s for w in words))

    def _open_item(self, item, _col=0):
        v = item.data(0, QtCore.Qt.ItemDataRole.UserRole)
        if not v:
            return
        kind, path = v
        if kind == "kampanya":
            self.open_campaign(path)
        else:
            self.open_flight(path)

    def select_latest_campaign(self, path):
        self.reload()
        self.open_campaign(path)

    # --- kampanya ---
    def open_campaign(self, d):
        self.play.setChecked(False)
        rows = fill_result_table(self.camp, os.path.join(d, "sonuc.csv"), with_record=True)
        ok = sum(r["sonuc"] == "GEÇTİ" for r in rows)
        self.camp_title.setText(f"{os.path.basename(d)} — {ok} / {len(rows)} kriter geçti")
        self.camp.resizeColumnsToContents()
        self.camp.horizontalHeader().setSectionResizeMode(1, QtWidgets.QHeaderView.ResizeMode.Stretch)
        self.stack.setCurrentWidget(self.camp_view)

    def _camp_open(self, row, _col):
        rec = self.camp.item(row, self.camp.columnCount() - 1).text()
        p = os.path.join(ROOT, rec)
        if os.path.exists(p):
            self.open_flight(p)

    # --- uçuş ---
    def open_flight(self, path):
        self.play.setChecked(False)
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.CursorShape.WaitCursor)
        try:
            c = kriterler.load(path)
            if "est_roll" not in c:
                raise ValueError("bu kayıt otopilot kaydı değil (chain_demo?)")
            self.raw = c
            self.data = from_csv(c)
        except Exception as exc:
            QtWidgets.QApplication.restoreOverrideCursor()
            QtWidgets.QMessageBox.warning(self, "Kayıt açılamadı", f"{os.path.basename(path)}\n{exc}")
            return
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        self.path = path
        h = self.header = header_of(path)
        try:
            evs = [scn.Event(**e) for e in json.loads(h.get("olaylar", "[]"))]
        except (ValueError, TypeError):
            evs = []
        self.events = evs
        d = self.data
        t = d["t"]
        on = d["engaged"] > 0.5
        eng = t[np.argmax(on)] if on.any() else float("nan")
        self.head.setText(
            f"<b>{os.path.relpath(path, ROOT)}</b> — {h.get('mod', '?').upper()}, uçak {h.get('ucak', 'c172p?')}, "
            f"seed {h.get('seed', '?')}, senaryo <b>{h.get('senaryo', '—')}</b>, {t[-1]:.0f} s, "
            f"{len(t)} tik, devreye giriş {finite(eng)} s, FG donması {int(h.get('fg_donma_tik', 0)) * 0.01:.1f} s")
        self.plots.set_data(d)
        self.plots.set_events([(e.t, event_text(e)) for e in evs])
        self.slider.blockSignals(True)
        self.slider.setRange(0, int(t[-1] * 10))
        self.slider.setValue(0)
        self.slider.blockSignals(False)
        self._show_all()
        self._cursor(eng if np.isfinite(eng) else 0.0)
        self._evaluate()
        self.stack.setCurrentWidget(self.flight_view)

    def _evaluate(self):
        name = self.header.get("senaryo")
        path = os.path.join(SCN_DIR, f"{name}.yaml") if name else None
        self.crit.setRowCount(0)
        if not path or not os.path.exists(path):
            self.crit_title.setText("Kabul kriteri yok (kayıt senaryosuz uçulmuş: "
                                    f"{name or 'eski kayıt'})")
            return
        base = scn.load(path)
        sc = scn.Scenario(name=base.name, seed=base.seed, duration=base.duration, events=self.events,
                          criteria=base.criteria, path=path)
        try:
            rows = kriterler.evaluate(self.raw, sc)
        except Exception as exc:
            self.crit_title.setText(f"Kriterler değerlendirilemedi: {exc}")
            return
        extra = len(self.events) - len(base.events)
        ok = sum(r[3] for r in rows)
        note = f" — dikkat: uçuşta {extra} ek emir verilmiş, sonuç senaryonun kendisi değil" if extra else ""
        self.crit_title.setText(f"Kabul kriterleri ({name}, kayıttan yeniden hesaplandı): "
                                f"{ok} / {len(rows)} geçti{note}")
        self.crit.setRowCount(len(rows))
        for r, (desc, v, lim, passed) in enumerate(rows):
            vals = (desc, "olmadı" if np.isinf(v) else f"{v:.2f}", lim, ("✅ GEÇTİ" if passed else "❌ KALDI"))
            for c, txt in enumerate(vals):
                it = QtWidgets.QTableWidgetItem(txt)
                it.setBackground(OK_BG if passed else BAD_BG)
                it.setForeground(QtGui.QColor("#1a1a19"))
                self.crit.setItem(r, c, it)

    def _show_all(self):
        if self.data is not None:
            self.plots.set_xrange(0.0, float(self.data["t"][-1]))

    # --- imleç / oynatma ---
    def _cursor(self, x, from_slider=False):
        if self.data is None:
            return
        t = self.data["t"]
        x = float(np.clip(x, t[0], t[-1]))
        self.cursor_t = x
        self.plots.set_cursor(x)
        if not from_slider:
            self.slider.blockSignals(True)
            self.slider.setValue(int(x * 10))
            self.slider.blockSignals(False)
        i = int(np.clip(np.searchsorted(t, x), 0, len(t) - 1))
        d = self.data
        self.tlabel.setText(f"t = {t[i]:6.1f} s")
        link = {LINK_DOWN: "KART KOPUK", LINK_ALIGN: "hizalama"}.get(int(d["link"][i]), "tamam")
        f = finite
        self.readout.setText(
            f"t          {t[i]:.2f} s\n"
            f"otopilot   {'devrede' if d['engaged'][i] > 0.5 else 'kapalı'}\n"
            f"bağlantı   {link}\n"
            f"arıza      {fault_text(d['fault'][i])}\n\n"
            f"           gerçek  kestirim  hedef\n"
            f"irtifa  {f(d['alt'][i]):>9} {f(d['est_alt'][i]):>9} {f(d['tgt_alt'][i]):>7}\n"
            f"heading {f(d['hdg'][i] % 360):>9} {f(d['est_hdg'][i] % 360):>9} {f(d['tgt_hdg'][i] % 360):>7}\n"
            f"hız     {f(d['ias'][i]):>9} {f(d['est_ias'][i]):>9} {f(d['tgt_spd'][i]):>7}\n"
            f"roll    {f(d['roll'][i]):>9} {f(d['est_roll'][i]):>9} {f(d['roll_cmd'][i]):>7}\n"
            f"pitch   {f(d['pitch'][i]):>9} {f(d['est_pitch'][i]):>9}\n\n"
            f"aileron  {f(d['ail'][i], '{:+.3f}')}\n"
            f"elevator {f(d['ele'][i], '{:+.3f}')}\n"
            f"gaz      {f(d['thr'][i], '{:.3f}')}\n\n"
            f"(roll satırında üçüncü sütun\n roll komutu)")

    def _toggle_play(self, on):
        self.play.setText("⏸ durdur" if on else "▶ oynat")
        if on and self.data is not None:
            if self.cursor_t >= self.data["t"][-1] - 0.1:
                self._cursor(0.0)
            self.timer.start(50)
        else:
            self.timer.stop()

    def _tick(self):
        if self.data is None:
            return
        x = self.cursor_t + 0.05 * SPEEDS[self.speed.currentIndex()]
        if x >= self.data["t"][-1]:
            x = self.data["t"][-1]
            self.play.setChecked(False)
        self._cursor(x)
        # imleç görünür pencereden çıkarsa pencereyi kaydır
        a, b = self.plots.plots[0].viewRange()[0]
        if x > b or x < a:
            w = b - a
            self.plots.plots[0].setXRange(x - 0.1 * w, x + 0.9 * w, padding=0.0)
